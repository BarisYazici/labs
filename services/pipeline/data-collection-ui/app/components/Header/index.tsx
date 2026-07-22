import clsx from 'clsx'
import { NavLink, type NavLinkProps, useMatches } from 'react-router'

import FrankaLogo from './running_girl.svg?react'

type FrankaLinkProps = Omit<NavLinkProps, 'className'>
type ControlMode = 'IDLE' | 'TELEOP' | 'INFERENCE'
type RootData = {
  controlMode: {
    mode: ControlMode
    available: boolean
    message?: string | null
  }
}

const MODE_LABEL: Record<ControlMode, string> = {
  IDLE: 'Idle',
  TELEOP: 'Teleop',
  INFERENCE: 'Inference',
}

function isControlMode(value: unknown): value is ControlMode {
  return value === 'IDLE' || value === 'TELEOP' || value === 'INFERENCE'
}

// Mode switching is now implicit (backend flips the mux source when teleop or
// inference is started/stopped), so the header only ever displays the current
// mode — it never sets it. Page loaders that poll (data-collection, inference)
// expose `controlMode` as a plain string on their own loader data and refresh
// on every poll tick; the root loader only re-fetches on pathname change (see
// shouldRevalidate in root.tsx), so it's used only as a fallback for routes
// that don't surface their own control mode (e.g. episodes). A page-sourced
// mode is therefore fresher; a root-sourced one can lag until navigation but
// is never frozen forever.
function useDisplayedControlMode(): { mode: ControlMode; available: boolean; message?: string | null } {
  const matches = useMatches()

  let mode: ControlMode | undefined
  for (let i = matches.length - 1; i >= 0; i--) {
    const routeData = matches[i]?.data
    if (typeof routeData === 'object' && routeData !== null && 'controlMode' in routeData) {
      const value = (routeData as { controlMode: unknown }).controlMode
      if (isControlMode(value)) {
        mode = value
        break
      }
    }
  }

  const rootData = matches.find((match) => match.id === 'root')?.data as RootData | undefined
  const fromRoot = rootData?.controlMode

  return {
    mode: mode ?? fromRoot?.mode ?? 'IDLE',
    available: fromRoot?.available ?? false,
    message: fromRoot?.message,
  }
}

export function FrankaLink({ children, ...props }: FrankaLinkProps) {
  return (
    <NavLink
      {...props}
      className={({ isActive, isPending, isTransitioning }) =>
        clsx(
          'h-fit text-base leading-none font-bold',
          isActive && 'text-white',
          !isActive && !(isPending || isTransitioning) && 'text-adriatic-300',
          (isPending || isTransitioning) && 'from-adriatic-300 to-adriatic-300 shimmer-text bg-linear-to-r via-white',
        )
      }
    >
      {children}
    </NavLink>
  )
}

export default function Header() {
  const { mode, available, message } = useDisplayedControlMode()

  return (
    <header className='bg-franka-blue-600 flex w-full flex-row items-center justify-start gap-10 px-10 py-6 select-none'>
      <FrankaLogo className='h-8 w-8 fill-white' />
      <FrankaLink to='/collect'>COLLECT DATA</FrankaLink>
      <FrankaLink to='/episodes'>EPISODES</FrankaLink>
      <FrankaLink to='/inference'>INFERENCE</FrankaLink>
      <div className='ms-auto flex items-center gap-2' title={message ?? 'Control source mux'}>
        <span className='text-adriatic-300 text-sm font-bold'>CONTROL MODE</span>
        <span className='bg-franka-blue-500 rounded-sm px-3 py-2 text-sm font-bold text-white'>
          {MODE_LABEL[mode]}
        </span>
        <span
          className={clsx('h-2.5 w-2.5 rounded-full', available ? 'bg-positive' : 'bg-negative')}
          title={message ?? (available ? 'Control source mux connected' : 'Control source mux unavailable')}
        />
      </div>
    </header>
  )
}
