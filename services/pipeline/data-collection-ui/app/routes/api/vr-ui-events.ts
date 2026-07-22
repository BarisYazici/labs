import type { Route } from './+types/vr-ui-events'

export async function loader({ request, context: { DATA_COLLECTION_URL: baseUrl } }: Route.LoaderArgs) {
  const requestUrl = new URL(request.url)
  const backendUrl = new URL('/api/v1/vr/ui-events', baseUrl)
  backendUrl.searchParams.set('after', requestUrl.searchParams.get('after') ?? '0')
  backendUrl.searchParams.set('wait_s', '15')

  const response = await fetch(backendUrl, { signal: request.signal })
  return new Response(response.body, {
    status: response.status,
    headers: {
      'Content-Type': response.headers.get('Content-Type') ?? 'application/json',
      'Cache-Control': 'no-store',
    },
  })
}
