"""Shared continuous policy for the two hands and a separate value network."""
import numpy as np

FEATURES = 64
HIDDEN = 320
ACT = 4
STD = .18
GAMMA = .995
LAMBDA = .97
CLIP = .2


def init(rng):
    params = {}
    for head, width in [('pi',ACT), ('vf',1)]:
        sizes = (FEATURES,HIDDEN,HIDDEN,width)
        for i,(n,m) in enumerate(zip(sizes,sizes[1:])):
            scale = (1./np.sqrt(n)) if i<2 else (.01 if head=='pi' else .1)/np.sqrt(n)
            params[f'{head}w{i}'] = (rng.normal(size=(n,m))*scale).astype('f')
            params[f'{head}b{i}'] = np.zeros(m,'f')
    return params


def forward(p, head, x, cache=False):
    h = [x]
    for i in range(3):
        y = h[-1] @ p[head+'w'+str(i)] + p[head+'b'+str(i)]
        h.append(np.tanh(y) if i<2 else y)
    return h if cache else h[-1]


def backward(p, head, h, grad):
    result = {}
    for i in (2,1,0):
        w,b = head+'w'+str(i),head+'b'+str(i)
        result[w] = h[i].T @ grad
        result[b] = grad.sum(axis=0)
        if i:
            grad = (grad @ p[w].T)*(1.-h[i]**2)
    return result


def adam(p, grads, optimizer, head, rate):
    # Clip the combined gradient before updating independent Adam moments.
    norm = np.sqrt(sum(float((g*g).sum()) for g in grads.values()))
    if not np.isfinite(norm):
        raise FloatingPointError('non-finite gradient')
    step = head+'_step'
    t = int(optimizer.get(step,0))+1
    optimizer[step] = np.array(t)
    for k,g in grads.items():
        g = g*min(1.,.5/max(norm,1.e-9))
        if 'm'+k not in optimizer:
            optimizer['m'+k] = np.zeros_like(g)
            optimizer['v'+k] = np.zeros_like(g)
        m,v = optimizer['m'+k],optimizer['v'+k]
        m *= .9
        m += .1*g
        v *= .999
        v += .001*g*g
        p[k] -= rate*(m/(1-.9**t))/(np.sqrt(v/(1-.999**t))+1.e-8)


def gae(rewards, values):
    """Axes are episode, time, arm. Both arms terminate at the last frame."""
    out = np.empty_like(values)
    nxt = acc = 0.
    for t in reversed(range(rewards.shape[1])):
        value = values[:,t]
        acc = rewards[:,t] + GAMMA*nxt-value + GAMMA*LAMBDA*acc
        out[:,t] = acc
        nxt = value
    return out


def logp(u, mu):
    # Constants and tanh Jacobians cancel in the ratio at the same latent action.
    return -.5*np.sum(((u-mu)/STD)**2,axis=-1)


def update(p, optimizer, batches, rng, epochs=3, batch_size=1024):
    obs,u,old,reward,active = [np.stack(parts) for parts in zip(*batches)]
    x = obs.reshape(-1,FEATURES)
    v = forward(p,'vf',x).reshape(reward.shape)
    adv = gae(reward,v)
    target = (adv+v).reshape(-1)
    mask = active.reshape(-1)
    u,old = u.reshape(-1,ACT),old.reshape(-1,ACT)
    weights = adv.reshape(-1)
    weights = (weights-weights[mask].mean())/(weights[mask].std()+1.e-6)
    old_logp = logp(u,old)
    metrics = []
    stopped = False
    for _ in range(epochs):
        order = rng.permutation(len(x))
        for start in range(0,len(x),batch_size):
            j = order[start:start+batch_size]
            h = forward(p,'vf',x[j],True)
            grad = np.clip(h[-1][:,0]-target[j],-2.,2.)[:,None]/len(j)
            adam(p,backward(p,'vf',h,grad),optimizer,'vf',3.e-4)
            j = j[mask[j]]
            if not len(j) or stopped:
                continue
            h = forward(p,'pi',x[j],True)
            mu = h[-1]
            kl = .5*np.mean(np.sum(((mu-old[j])/STD)**2,axis=-1))
            if kl > .03:
                stopped = True
                continue
            ratio = np.exp(np.clip(logp(u[j],mu)-old_logp[j],-20.,20.))
            a = weights[j]
            clipped = ((ratio>1+CLIP)&(a>0)) | ((ratio<1-CLIP)&(a<0))
            coeff = np.where(clipped,0.,-ratio*a)/len(j)
            grad = coeff[:,None]*(u[j]-mu)/(STD*STD)
            adam(p,backward(p,'pi',h,grad),optimizer,'pi',6.e-5)
            metrics.append((float(kl),float(clipped.mean())))
    if not metrics or not all(np.isfinite(x).all() for x in p.values()):
        raise FloatingPointError('invalid PPO update')
    return dict(mean_kl=float(np.mean(metrics,axis=0)[0]),clip_fraction=float(np.mean(metrics,axis=0)[1]),
                value_mse=float(np.mean((forward(p,'vf',x)[:,0]-target)**2)),
                policy_batches=len(metrics),kl_stop=stopped,active_actions=int(mask.sum()))
