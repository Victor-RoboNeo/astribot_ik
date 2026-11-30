"""Train the chassis decision head on independently generated motion windows."""
from argparse import ArgumentParser
import json
import math
from pathlib import Path

import torch
import torch.nn.functional as F

from chassis_chunk import (CHUNK_VERSION, DEAD_V, DEAD_W, DT, ENTER, FEATURES, SPEED, STEPS,
                           ChunkPolicy, motion_features, rotate)


CASES = ('forward_backward','left_right','diagonal','chassis_yaw','mixed_xy_yaw',
         'rest_and_wrist_spin','one_hand','opposing','hand_midpoint_orbit','vertical','asynchronous','small_shared_pulse')
PROFILES = ('constant','accelerate','decelerate','start_late','stop_and_hold','reverse','two_pulses','coast')


def generated(n, seed):
    g = torch.Generator().manual_seed(seed)

    def rand(*shape):
        return torch.rand(*shape, generator=g)

    def gauss(*shape):
        return torch.randn(*shape, generator=g)

    case = torch.arange(n)%len(CASES)
    profile = (torch.arange(n)//len(CASES))%len(PROFILES)
    uniform = case < 5
    direction = torch.where(rand(n) < .5,-1.,1.)
    heading = torch.where(case == 0,0.,torch.where(case == 1,math.pi/2,2*math.pi*rand(n)))
    heading = heading+.13*gauss(n)
    xy = (.010+.150*rand(n)**1.3)*direction
    xy *= (case != 3)
    angle = (.024+.34*rand(n)**1.3)*torch.where(rand(n) < .5,-1.,1.)*(case >= 3)
    speed = torch.stack((xy*heading.cos(), xy*heading.sin(), angle),-1)

    # Vary multiple velocities inside one 0.6 s window. Interpolated velocities
    # give continuous paths; speed changes, phase and endpoints vary independently.
    knots = speed.new_tensor([[1,1,1,1,1], [.12,.34,.58,.8,1], [1,.8,.53,.29,.10],
                              [0,0,.23,.67,1], [1,.73,.25,0,0], [.8,.55,0,-.57,-1],
                              [0,.83,.20,1,.42], [.35,.87,1,.93,.88]])[profile]
    time = (torch.arange(STEPS+1)[None]/STEPS + .10*(rand(n,1)-.5)).clamp(0,1)
    k = time*4; idx = k.long().clamp_max(3); frac = k-idx
    phase = torch.lerp(knots.gather(1,idx),knots.gather(1,idx+1),frac)
    # Some turns accelerate out of phase with the translation.
    phase_yaw = torch.lerp(phase,phase.flip(1),rand(n,1)*.75*(case==4)[:,None])
    velocity = torch.cat((phase[...,None]*speed[:,None,:2],phase_yaw[...,None]*speed[:,None,2:]),-1)
    path = torch.cat((torch.zeros_like(velocity[:,:1]), ((velocity[:,1:]+velocity[:,:-1])*(.5*DT)).cumsum(1)),1)

    center = torch.stack((.22+.42*rand(n),.11*gauss(n)),-1)
    span = torch.stack((.14*gauss(n),.30+.43*rand(n)),-1)
    home = torch.stack((center+.5*span,center-.5*span),1)
    z = (.89+.35*rand(n,1)+.08*gauss(n,2))[:,None].expand(n,STEPS+1,2)
    pose = home[:,None].expand(n,STEPS+1,2,2).clone()
    ori = rotate(pose,path[...,None,2])
    rigid = ori+path[:,:,None,:2]
    pose = torch.where(uniform[:,None,None,None],rigid,pose)

    # Keep negatives spatially realistic: spinning in place, moving only one
    # hand, stretching, orbiting the hand midpoint, and individual hand motion.
    local_move = path[:,:,:2]
    sign = torch.where(rand(n) < .5,-1.,1.)
    both = torch.stack((sign,-sign),1)
    pose += ((case == 6)[:,None,None,None] * (both>0)[:,None,:,None] * local_move[:,:,None,:])
    pose += ((case == 7)[:,None,None,None] * both[:,None,:,None] * local_move[:,:,None,:])
    midpoint = rotate(home[:,None]-center[:,None,None],path[...,None,2])+center[:,None,None]
    pose = torch.where((case==8)[:,None,None,None],midpoint,pose)
    async_move = torch.stack((local_move,.7*rotate(local_move.flip(1)-local_move[:,-1:],.80*sign[:,None])),2)
    pose += (case==10)[:,None,None,None]*async_move
    pulse_t = ((time-rand(n,1)*.9)/(.12+.27*rand(n,1))).clamp(0,1)
    pulse = pulse_t.mul(math.pi).sin().square()*(.002+.004*rand(n,1))
    pose += (case==11)[:,None,None,None]*pulse[:,:,None,None]*torch.stack((heading.cos(),heading.sin()),1)[:,None,None]
    z = z + ((case==9)[:,None,None] * phase[:,:,None] * (.005+.08*rand(n,1,2)))
    # Fingers/arms can add small independent motion on top of intended rigid travel.
    # Use continuous drift and small jitter, rather than noisy velocity labels.
    pose += gauss(n,1,2,2)*time[:,:,None,None]*(.0035*uniform[:,None,None,None])
    pose += (rand(n,1,1,1)*.0006+.00010)*gauss(n,STEPS+1,2,2)
    wrist = torch.cat((pose,z[...,None]),-1)

    label = velocity[:,-3:].mean(1) * uniform[:,None]
    norm = label[:,:2].norm(dim=1,keepdim=True)
    label[:,:2] *= (SPEED[0]/norm.clamp_min(1e-8)).clamp_max(1.)
    label[:,2].clamp_(-SPEED[2],SPEED[2])
    distance = torch.cdist(path[:,:,:2],path[:,:,:2]).amax((1,2))
    turn = path[:,:,2].amax(1)-path[:,:,2].amin(1)
    active = torch.stack(((norm[:,0] >= DEAD_V) & (distance >= .006),
                          (label[:,2].abs() >= DEAD_W) & (turn >= .009)),1)
    label *= active[:,[0,0,1]]
    return motion_features(wrist),label/label.new_tensor(SPEED),active.float(),case,profile


def dataset(size, seed):
    # Keep all class/profile combinations in each generation batch.
    blocks = [generated(min(4096,size-i),seed+1_003*i) for i in range(0,size,4096)]
    return tuple(torch.cat(x) for x in zip(*blocks))


@torch.no_grad()
def report(model, data):
    x, v, active, case, profile = data
    prob, pred = model(x)
    guess = prob.sigmoid()>=ENTER
    demand = active.bool()
    error = ((pred*guess[:,[0,0,1]]-v).abs()*v.new_tensor(SPEED))
    output = {}
    for key, label in [('total',torch.ones_like(case,dtype=torch.bool))]+[(c,case==i) for i,c in enumerate(CASES)]:
        mask = label[:,None]
        pos = (mask & demand).sum(0); neg = (mask & ~demand).sum(0)
        recall = (mask & demand & guess).sum(0)/pos.clamp_min(1)
        false = (mask & ~demand & guess).sum(0)/neg.clamp_min(1)
        output[key] = dict(windows=int(label.sum()), active=pos.tolist(), active_recall=[float(r) if p else None for r,p in zip(recall,pos)],
                           false_positive_rate=[float(r) if p else None for r,p in zip(false,neg)],
                           velocity_mae=error[label].mean(0).tolist())
    output['profile_windows'] = {p:int((profile==i).sum()) for i,p in enumerate(PROFILES)}
    return output


def train(a):
    torch.manual_seed(a.seed)
    torch.set_num_threads(a.threads)
    a.out.mkdir(parents=True, exist_ok=True)
    data, holdout = dataset(a.windows,a.seed*10_003+9),dataset(a.holdout,a.seed*100_003+13)
    model = ChunkPolicy()
    opt = torch.optim.AdamW(model.parameters(),lr=.002, weight_decay=.002)
    best, best_epoch = float('inf'), 0
    for epoch in range(1,a.epochs+1):
        for ids in torch.randperm(len(data[0])).split(1024):
            x, v, active = (z[ids] for z in data[:3])
            logits, command = model(x)
            loss = F.binary_cross_entropy_with_logits(logits,active) + 2*F.smooth_l1_loss(command,v,beta=.10)
            opt.zero_grad(set_to_none=True); loss.backward(); opt.step()
        scores = report(model,holdout)
        quality = sum(scores['total']['velocity_mae']) + .1*sum(scores['total']['false_positive_rate'])
        print(json.dumps(dict(epoch=epoch, **scores['total'])),flush=True)
        if quality < best:
            best, best_epoch = quality, epoch
            torch.save(dict(model=model.state_dict(),version=CHUNK_VERSION,features=FEATURES,
                            history_ticks=STEPS,speed=SPEED,seed=a.seed,train_windows=a.windows,epoch=epoch),
                       a.out/'chassis_chunk.pt.tmp')
            (a.out/'chassis_chunk.pt.tmp').replace(a.out/'chassis_chunk.pt')
    training_distribution = dict(case={c:int((data[3]==i).sum()) for i,c in enumerate(CASES)},
                                 profile={p:int((data[4]==i).sum()) for i,p in enumerate(PROFILES)})
    (a.out/'training.json').write_text(json.dumps(dict(train_windows=a.windows,selection_windows=a.holdout,
            seed=a.seed,selected_epoch=best_epoch,distribution=training_distribution,
            selection=report(ChunkPolicy.load(a.out/'chassis_chunk.pt'),holdout),
            independent=report(ChunkPolicy.load(a.out/'chassis_chunk.pt'),dataset(a.holdout,a.seed*910_009+71)),
            qualification='synthetic dual-wrist intent only; official physics replay is separate'),indent=2)+'\n')


if __name__ == '__main__':
    p = ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--windows',type=int,default=200_000)
    p.add_argument('--holdout',type=int,default=12000)
    p.add_argument('--epochs',type=int,default=12)
    p.add_argument('--threads',type=int,default=4)
    p.add_argument('--seed',type=int,default=2026112206)
    train(p.parse_args())
