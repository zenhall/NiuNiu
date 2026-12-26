"""PPO for env.WalkEnv on the CPU (mujoco.rollout threads + a small torch MLP), with a left/right mirror-symmetry loss on the
actor (Felis-style obs; mirror maps in env.py). From the repo root:
    .venv/bin/python sim/train.py --name r1 [--iters 1000] [--envs 1024] [--resume path] [--sym 1.0]
Writes sim/runs/<name>/policy_<iter>.pt (actor, critic, observation normalizers, env settings) and train.log."""
import argparse, math, os, sys, time
import numpy as np
import torch, torch.nn as nn

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import env as E
import model as M


class Norm:
    def __init__(self, n): self.mean = np.zeros(n, np.float64); self.var = np.ones(n, np.float64); self.count = 1e-4
    def update(self, x):
        b = x.shape[0]; m, v = x.mean(0), x.var(0); d = m - self.mean; tot = self.count + b
        self.var = (self.var * self.count + v * b + d * d * self.count * b / tot) / tot
        self.mean = self.mean + d * b / tot; self.count = tot
    def __call__(self, x): return np.clip((x - self.mean) / np.sqrt(self.var + 1e-8), -8, 8).astype(np.float32)
    def state(self): return dict(mean=self.mean, var=self.var, count=self.count)
    def load(self, s): self.mean, self.var, self.count = s["mean"], s["var"], s["count"]


def mlp(i, hidden, o):
    layers, last = [], i
    for h in hidden: layers += [nn.Linear(last, h), nn.ELU()]; last = h
    return nn.Sequential(*layers, nn.Linear(last, o))


class AC(nn.Module):
    def __init__(self, n_obs, n_priv, n_act, std=0.6):
        super().__init__()
        self.actor = mlp(n_obs, [128, 128], n_act); self.critic = mlp(n_priv, [256, 128, 64], 1)
        self.log_std = nn.Parameter(torch.full((n_act,), math.log(std)))
    def dist(self, o): return torch.distributions.Normal(self.actor(o), self.log_std.exp())


_MI = torch.tensor([0, 1, 3, 2, 5, 4]); _MS = torch.tensor([-1.0, 1, 1, 1, 1, 1])


def mirror_t(a): return a[:, _MI] * _MS


def apply_sets(sets):
    for kv in sets:
        k, v = kv.split("="); d, key = k.split(".")
        tgt = E.G if d == "G" else E.W
        if key not in tgt: raise SystemExit(f"--set {kv}: no such setting")
        tgt[key] = (v.lower() == "true") if v.lower() in ("true", "false") else tuple(map(float, v.split(","))) if "," in v else float(v)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", default="w1"); ap.add_argument("--iters", type=int, default=1200)
    ap.add_argument("--envs", type=int, default=1024); ap.add_argument("--steps", type=int, default=24)
    ap.add_argument("--threads", type=int, default=8); ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--resume", default=None)
    ap.add_argument("--sym", type=float, default=1.0, help="mirror-symmetry loss weight")
    ap.add_argument("--set", nargs="*", default=[], help="env overrides, e.g. W.slip=-20 G.cadence=true G.vx=0,0.22")
    ap.add_argument("--std", type=float, default=0.6); ap.add_argument("--std_min", type=float, default=0.15)
    ap.add_argument("--log_every", type=int, default=20); ap.add_argument("--save_every", type=int, default=200)
    a = ap.parse_args()
    if a.resume:                                                         # inherit the run's settings, then apply --set on top
        E.settings(torch.load(a.resume, weights_only=False))
    apply_sets(a.set)
    torch.manual_seed(a.seed); torch.set_num_threads(4)
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "runs", a.name); os.makedirs(out, exist_ok=True)
    env = E.WalkEnv(a.envs, seed=a.seed, threads=a.threads)
    print(f"model: {M.REAL}, leg {M.LEG_L * 1000:.0f} mm, mass {env.base.body_subtreemass[1] * 1000:.1f} g; G {E.G}; W {E.W}", flush=True)
    ac = AC(env.n_obs, env.n_priv, env.n_act, std=a.std); on, pn = Norm(env.n_obs), Norm(env.n_priv)
    if a.resume:
        ck = torch.load(a.resume, weights_only=False); ac.load_state_dict(ck["ac"]); on.load(ck["obs_norm"]); pn.load(ck["priv_norm"])
        with torch.no_grad(): ac.log_std.fill_(math.log(a.std))
    opt = torch.optim.Adam(ac.parameters(), lr=1e-3)
    gamma, lam, clip, ent_c, lr, kl_target = 0.99, 0.95, 0.2, 0.01, 1e-3, 0.01
    N, T = a.envs, a.steps
    obs, priv = env.reset()
    log = open(os.path.join(out, "train.log"), "a")
    ep_len = np.zeros(N); done_len, falls, n_done = [], 0, 0; t0 = time.time(); steps = 0
    for it in range(a.iters + 1):
        O = np.zeros((T, N, env.n_obs), np.float32); OR = np.zeros((T, N, env.n_obs), np.float32); P = np.zeros((T, N, env.n_priv), np.float32)
        A = np.zeros((T, N, 6), np.float32); LP = np.zeros((T, N), np.float32); R = np.zeros((T, N), np.float32)
        D = np.zeros((T, N), np.float32); V = np.zeros((T + 1, N), np.float32)
        err_v, terms = [], {}
        for t in range(T):
            on.update(obs); pn.update(priv)
            o, p = torch.from_numpy(on(obs)), torch.from_numpy(pn(priv))
            with torch.no_grad():
                d = ac.dist(o); act = d.sample(); lp = d.log_prob(act).sum(1); v = ac.critic(p).squeeze(1)
            OR[t] = obs; O[t], P[t], A[t], LP[t], V[t] = o.numpy(), p.numpy(), act.numpy(), lp.numpy(), v.numpy()
            cmd = env.cmd.copy()
            obs, priv, r, done, info = env.step(act.numpy().astype(np.float64))
            if info["timeout"].any():                                   # time-outs are not failures: bootstrap
                with torch.no_grad(): vf = ac.critic(torch.from_numpy(pn(info["final_priv"]))).squeeze(1).numpy()
                r = r + gamma * vf * info["timeout"]
            R[t], D[t] = r, done
            ep_len += 1; n_done += int(done.sum()); falls += int(info["fell"].sum())
            done_len += list(ep_len[done]); ep_len[done] = 0
            mv = np.abs(cmd[:, 0]) > 0.03
            err_v.append((np.abs(info["vx"] - cmd[:, 0])[mv]).mean())
            for k, x in info["terms"].items(): terms[k] = terms.get(k, 0) + x / T
        with torch.no_grad(): V[T] = ac.critic(torch.from_numpy(pn(priv))).squeeze(1).numpy()
        adv = np.zeros((T, N), np.float32); last = 0
        for t in reversed(range(T)):
            nd = 1.0 - D[t]
            delta = R[t] + gamma * V[t + 1] * nd - V[t]
            last = delta + gamma * lam * nd * last; adv[t] = last
        ret = adv + V[:T]
        f = lambda x: torch.from_numpy(x.reshape(T * N, *x.shape[2:]))
        O_, P_, A_, LP_, ADV, RET, V_ = f(O), f(P), f(A), f(LP), f(adv), f(ret), f(V[:T])
        OM_ = torch.from_numpy(on(E.mirror_obs(OR.reshape(T * N, -1))))       # mirrored observations, same normalizer
        ADV = (ADV - ADV.mean()) / (ADV.std() + 1e-8)
        kls = []
        for ep in range(5):
            perm = torch.randperm(T * N)
            for mb in perm.chunk(4):
                d = ac.dist(O_[mb]); lp = d.log_prob(A_[mb]).sum(1); ratio = (lp - LP_[mb]).exp()
                pl = -torch.min(ratio * ADV[mb], ratio.clamp(1 - clip, 1 + clip) * ADV[mb]).mean()
                v = ac.critic(P_[mb]).squeeze(1); vc = V_[mb] + (v - V_[mb]).clamp(-clip, clip)
                vl = torch.max((v - RET[mb]) ** 2, (vc - RET[mb]) ** 2).mean()
                mu_m = ac.actor(OM_[mb])
                sym = ((d.mean - mirror_t(mu_m)) ** 2).mean()
                loss = pl + 1.0 * vl - ent_c * d.entropy().sum(1).mean() + a.sym * sym
                opt.zero_grad(); loss.backward(); nn.utils.clip_grad_norm_(ac.parameters(), 1.0); opt.step()
                with torch.no_grad():
                    kl = (LP_[mb] - lp).mean().item(); kls.append(kl)
                    if kl > 2 * kl_target: lr = max(1e-5, lr / 1.5)
                    elif 0 < kl < kl_target / 2: lr = min(1e-3, lr * 1.5)
                    for g in opt.param_groups: g["lr"] = lr
        with torch.no_grad(): ac.log_std.clamp_(math.log(a.std_min if it < a.iters * 0.7 else 0.08), math.log(1.0))   # keep exploring for the first 70 %
        steps += T * N
        if it % a.log_every == 0 or it == a.iters:
            msg = (f"it {it:4d} steps {steps / 1e6:5.1f}M {steps / (time.time() - t0):6.0f}/s rew {R.mean():6.3f} ep_len {np.mean(done_len[-2000:]) if done_len else 0:5.0f} "
                   f"falls/ep {falls / max(n_done, 1):.2f} |vx err| {np.mean(err_v):.3f} std {ac.log_std.exp().mean().item():.2f} lr {lr:.1e} "
                   + " ".join(f"{k} {v:+.2f}" for k, v in terms.items()) + f" sym {sym.item():.4f}")
            print(msg, flush=True); log.write(msg + "\n"); log.flush(); falls = n_done = 0
        if it % a.save_every == 0 or it == a.iters:
            torch.save(dict(ac=ac.state_dict(), obs_norm=on.state(), priv_norm=pn.state(), it=it, G=dict(E.G), W=dict(E.W)), os.path.join(out, f"policy_{it}.pt"))


if __name__ == "__main__":
    main()
