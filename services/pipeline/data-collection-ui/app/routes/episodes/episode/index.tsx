import { redirect } from 'react-router'

import usePollLoader from '@/api/polling/usePollLoader'
import Container from '@/components/Container'
import Separator from '@/components/Container/Separator'
import ContainerTitle from '@/components/Container/Title'
import EpisodeActions from '@/components/EpisodeActions'
import EpisodeDetails from '@/components/EpisodeDetails'
import EpisodeReplay from '@/components/EpisodeReplay'
import secondsToMMSS from '@/utils/secondsToMMSS'
import unwrapOrThrow from '@/utils/unwrapOrThrow'
import useLocalizedDateTime from '@/utils/useLocalizedDateTime'

import type { Route } from './+types/index'

export async function loader({
  params: { episode_id },
  context: { DATA_COLLECTION_CLIENT: client, EPISODE_VIZ_PORT: episodeVizPort },
}: Route.LoaderArgs) {
  const episode = await unwrapOrThrow(
    client.GET('/api/v1/episodes/{episode_id}', {
      params: { path: { episode_id } },
    }),
    {
      onHttpError: (res) => {
        if (res.response.status === 404) throw redirect('../')
      },
    },
  )

  const task = await unwrapOrThrow(
    client.GET('/api/v1/tasks/{task_id}', {
      params: { path: { task_id: episode.task_id } },
    }),
  )

  return {
    episodeVizPort,
    episode: {
      id: episode.episode_id,
      dateTimeIso: episode.created_at,
      duration: secondsToMMSS(episode.duration_seconds ?? 0),
      type: episode.label === 'REVIEW_SUCCESS' ? 'success' : episode.label === 'REVIEW_FAILED' ? 'failed' : 'unknown',
      taskDescription: task.description,
    },
  }
}

export default function Episode({
  loaderData: {
    episodeVizPort,
    episode: { id, dateTimeIso, duration, type, taskDescription },
  },
}: Route.ComponentProps) {
  usePollLoader(2000)
  const { date, time } = useLocalizedDateTime(dateTimeIso)

  return (
    <Container spacing='wide' className='static'>
      <ContainerTitle>{`Episode ${id}`}</ContainerTitle>
      <EpisodeDetails date={date} time={time} duration={duration} type={type} taskDescription={taskDescription} />
      <Separator />
      <ContainerTitle>Replay</ContainerTitle>
      <EpisodeReplay episodeId={id} port={episodeVizPort} />
      <Separator />
      <ContainerTitle>Actions</ContainerTitle>
      <EpisodeActions id={id} />
    </Container>
  )
}
