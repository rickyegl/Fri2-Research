"""Small categorical actor and value function with one row per observed arm/object pair."""
import numpy as np

from .env import K, N


def rewards(rows):
    # All cycles have the same duration. Failed, unsafe transfers cannot earn success.
    return np.array([float(r['success']) + .10*r['sustained_lift']
                     - .70*bool(r['collision']) - .45*r['premature_release']
                     - .80*(r['outcome']=='joint_limit') - .02*r['early_touch']
                     for r in rows])


def softmax(logits):
    exp = np.exp(logits-logits.max(axis=1,keepdims=True))
    return exp/exp.sum(axis=1,keepdims=True)


def imitate(contexts, returns, success):
    """Clone successful moves from matched finite-action search, with exploration smoothing."""
    counts = np.zeros((N,K))
    values = np.zeros(N)
    for s in range(N):
        sel = contexts == s
        if not sel.any():
            continue
        quality = returns[sel].mean(axis=0)
        # Prefer the analytical policy in a near tie.
        quality[0] += .03
        for valid in success[sel]:
            if valid.any():
                best = np.argmax(np.where(valid,quality,-np.inf))
                counts[s,best] += 1
        values[s] = returns[sel].mean()
    # Dirichlet smoothing prevents a demonstrator from eliminating alternatives.
    prior = np.ones_like(counts)
    prior[:,0] += .5
    logits = np.log(counts + prior)
    return logits-logits.mean(axis=1,keepdims=True), values


def sample_actions(logits, states, rng):
    p = softmax(logits[states])
    u = rng.random((len(states),1))
    actions = np.minimum((p.cumsum(axis=1) < u).sum(axis=1),K-1)
    return actions, p[np.arange(len(states)),actions]


def update(logits, values, states, actions, old_probs, returns, epochs=6, clip=.2):
    """Full-batch PPO for a one-decision episode. Rewards are terminal returns."""
    ii = np.arange(len(states))
    counts = np.maximum(1,np.bincount(states,minlength=N))
    adv = returns - values[states]
    adv = (adv-adv.mean())/max(float(adv.std()),1.e-6)
    target = np.bincount(states,weights=returns,minlength=N)/counts
    present = np.unique(states)
    for _ in range(epochs):
        p = softmax(logits[states])
        ratio = p[ii,actions] / old_probs
        clipped = ((adv>0)&(ratio>1+clip)) | ((adv<0)&(ratio<1-clip))
        score = np.eye(K)[actions] - p
        gradient = (np.where(clipped,0.,adv*ratio)[:,None])*score
        logp = np.log(np.maximum(p,1.e-20))
        entropy = -(p*logp).sum(axis=1)
        gradient -= .008*p*(logp+entropy[:,None])
        step = np.zeros_like(logits)
        np.add.at(step,states,gradient)
        logits += .42*step/counts[:,None]
        np.clip(logits,-6.,6.,out=logits)
        values[present] += .25*(target[present]-values[present])
    if not np.isfinite(logits).all() or not np.isfinite(values).all():
        raise FloatingPointError('invalid model')
    return dict(clip_fraction=float(clipped.mean()), entropy=float(entropy.mean()),
                value_mse=float(np.mean((returns-values[states])**2)))
