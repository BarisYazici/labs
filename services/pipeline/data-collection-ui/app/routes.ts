import { index, prefix, route, type RouteConfig } from '@react-router/dev/routes'

export default [
  index('routes/index.tsx'),
  route('/collect', 'routes/data-collection/index.tsx'),
  route('/episodes', 'routes/episodes/index.tsx', [route(':episode_id', 'routes/episodes/episode/index.tsx')]),
  route('/inference', 'routes/inference/index.tsx'),
  ...prefix('/api', [
    route('platform', 'routes/api/platform.ts'),
    route('control-mode', 'routes/api/control-mode.ts'),
    route('episode', 'routes/api/episode.ts'),
    route('teleop', 'routes/api/teleop.ts'),
    route('follower-reset', 'routes/api/follower-reset.ts'),
    route('record-start', 'routes/api/record-start.ts'),
    route('record-stop', 'routes/api/record-stop.ts'),
    route('review', 'routes/api/review.ts'),
    route('task', 'routes/api/task.ts'),
    route('inference-start', 'routes/api/inference-start.ts'),
    route('inference-stop', 'routes/api/inference-stop.ts'),
    route('inference-set-task', 'routes/api/inference-set-task.ts'),
    route('arm-action', 'routes/api/arm-action.ts'),
    route('spine-action', 'routes/api/spine-action.ts'),
    route('robot-recover', 'routes/api/robot-recover.ts'),
    route('robot-gravity-comp', 'routes/api/robot-gravity-comp.ts'),
    route('vr-ui-events', 'routes/api/vr-ui-events.ts'),
  ]),
] satisfies RouteConfig
