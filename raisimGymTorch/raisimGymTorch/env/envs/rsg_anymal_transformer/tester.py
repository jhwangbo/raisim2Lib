"""Run or benchmark the standalone ANYmal transformer."""

import argparse
import json
from pathlib import Path
import time

from raisimGymTorch.env.openmp import configure_threads

if __name__ == '__main__':
    configure_threads('rsg_anymal_transformer')

import numpy as np
import torch
from raisimGymTorch.env.envs.rsg_anymal_transformer.transformer import advance, load_actor, make_env


@torch.inference_mode()
def evaluate(args, device, actor, state):
    env, dt = make_env(args, state['height_scan'], args.level)
    recording = False
    try:
        if (env.num_obs != state["config"]["obs_dim"] or env.num_acts != actor.head.out_features
                or dt != state['control_dt']):
            raise ValueError("Observation, action or control rate differs from training")
        for key in ('mean', 'var'):
            if state[key].shape != (env.num_obs,) or not torch.isfinite(state[key]).all():
                raise ValueError(f'Invalid normalization {key}')
        if (state['var'] < 0).any():
            raise ValueError('Negative observation variance')
        env.wrapper.setObStatistics(state['mean'].numpy(), state['var'].numpy(), 1e5)
        env.reset()
        obs = torch.as_tensor(env.observe(False), device=device)
        history = obs[:, None].repeat(1, actor.position.size(0), 1)
        dtype = actor.position.dtype
        if args.render:
            env.turn_on_visualization()
        if args.video:
            recording = env.start_video_recording(str(args.video.resolve()))
            if not recording:
                raise RuntimeError(env.get_video_status())

        steps = round(args.seconds / dt)
        resets = np.zeros(args.envs, dtype=int)
        stats = env.get_statistics()
        velocities, targets, latency = [], [], []
        start = time.perf_counter()
        for step in range(steps):
            if args.repeat_latest:
                history = history[:, -1:].expand_as(history)
            before = time.perf_counter()
            action = actor(history.to(dtype)).float().cpu().numpy()
            latency.append(1000 * (time.perf_counter() - before))
            if not np.isfinite(action).all():
                raise RuntimeError("Non-finite action")
            _, done, obs = env.step_and_observe(action, update_statistics=False)
            history = advance(history, torch.as_tensor(obs, device=device), torch.as_tensor(done, device=device))
            resets += done
            next_stats = env.get_statistics()
            if step >= round(1. / dt):
                targets.append(stats[~done, :3])
                velocities.append(next_stats[~done, 3:6])
            stats = next_stats
            if args.render and not args.video:
                time.sleep(max(0., start + (step + 1) * dt - time.perf_counter()))

        actual, target = np.concatenate(velocities), np.concatenate(targets)
        if not len(actual) or not np.isfinite(actual).all():
            raise RuntimeError("No valid tracking measurements")
        result = dict(seed=args.seed, level=args.level, seconds=steps * dt, envs=args.envs,
                      repeat_latest=args.repeat_latest,
                      completed=int((resets == 0).sum()), resets=int(resets.sum()),
                      target=target.mean(0, dtype=float).round(4).tolist(),
                      measured=actual.mean(0, dtype=float).round(4).tolist(),
                      mae=np.abs(actual - target).mean(0, dtype=float).round(4).tolist(),
                      inference_ms_p50_p95=np.percentile(latency[10:], [50, 95]).round(4).tolist())
        print(json.dumps(result), flush=True)
        if args.check:
            if resets.any():
                raise SystemExit("Locomotion check failed: episode reset")
            errors = np.abs(actual - target).reshape(-1, args.envs, 3).mean(0)
            if np.any(errors > [.35, .25, .3]):
                raise SystemExit("Locomotion check failed: excessive tracking error")
        return result
    finally:
        try:
            if recording and not env.stop_video_recording():
                raise RuntimeError(env.get_video_status())
        finally:
            if args.render:
                env.turn_off_visualization()
            env.close()


def benchmark(args, device, actor, state):
    completed = 0
    commands = ([1.5, 0., 0.], [2.5, 0., 0.], [1.5, .3, .5], [1.5, -.3, -.5], None)
    for level in (0, 4, 9):
        for index, command in enumerate(commands):
            trial = argparse.Namespace(**vars(args))
            trial.level, trial.command, trial.seed = level, command, args.seed + index
            completed += evaluate(trial, device, actor, state)['completed']
    print(json.dumps(dict(completed=completed, total=3 * len(commands) * args.envs,
                          repeat_latest=args.repeat_latest)))


@torch.inference_mode()
def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--benchmark', action='store_true', help='five commands on three terrain levels')
    parser.add_argument('--repeat-latest', action='store_true', help='replace the history with the latest frame')
    parser.add_argument('--envs', type=int)
    parser.add_argument('--threads', type=int, default=1)
    parser.add_argument('--seed', type=int, default=42)
    parser.add_argument('--backend', choices=['raisimDl', 'torch'])
    parser.add_argument('--device', choices=['cpu', 'cuda'], default='cpu')
    parser.add_argument('-w', '--weight', type=Path, required=True)
    parser.add_argument('--seconds', type=float, default=6.)
    parser.add_argument('--level', type=int, default=0)
    parser.add_argument('--command', nargs=3, type=float, metavar=('VX', 'VY', 'YAW_RATE'))
    parser.add_argument('--render', action='store_true')
    parser.add_argument('--video', type=Path, help='record the first robot to MP4')
    parser.add_argument('--check', action='store_true', help='require no resets and bounded mean absolute tracking errors')

    args = parser.parse_args()
    if args.envs is None:
        args.envs = 32 if args.benchmark else 1
    if min(args.threads, args.envs) < 1 or not 0 <= args.seed <= 2**31 - 5 - args.envs:
        parser.error('invalid thread count, environment count or seed')
    if args.command is not None and not np.isfinite(args.command).all():
        parser.error('command must be finite')
    torch.set_num_threads(1)
    device = torch.device(args.device)
    actor, state = load_actor(args.weight, device)
    if args.backend is None:
        args.backend = 'raisimDl' if device.type == 'cuda' else 'torch'
    if args.backend == 'raisimDl':
        if device.type != 'cuda' or not torch.cuda.is_bf16_supported():
            parser.error('raisimDl requires a BF16 CUDA device')
        if state['config']['width'] != 256 or state['config']['expansion'] != 4:
            parser.error('use --backend torch with the original narrow checkpoint')
        import raisim_dl
        backend = raisim_dl.Backend()
        actor = torch.compile(actor.bfloat16(), backend=backend, fullgraph=True, dynamic=False)
        example = torch.zeros(args.envs, state['config']['history'], state['config']['obs_dim'],
                              device=device, dtype=torch.bfloat16)
        actor(example)
        if backend.counts.get('ff') != 2:
            raise RuntimeError('Expected two raisimDl feed-forward blocks')
        print('raisimDl inference', backend.counts)

    if args.benchmark:
        if args.video or args.render or args.command or args.check or args.seconds != 6 or args.level:
            parser.error('benchmark uses fixed headless trials')
        args.seconds = 4.
        benchmark(args, device, actor, state)
    else:
        if args.video and (args.video.suffix.lower() != '.mp4' or args.video.exists()):
            parser.error('use a new .mp4 filename')
        if not np.isfinite(args.seconds) or args.seconds < 2:
            parser.error('use at least two seconds for evaluation')
        if args.check and (args.seconds < 4 or args.command is None):
            parser.error('--check requires --command and at least four seconds')
        args.render = args.render or bool(args.video)
        evaluate(args, device, actor, state)


if __name__ == '__main__':
    main()
