import clsx from 'clsx'
import { NavLink, type NavLinkProps, useRouteLoaderData } from 'react-router'

import { EMPTY_PLATFORM, type PlatformStatus } from '@/api/data-collection/platform'
import usePlatform from '@/api/polling/usePlatform'
import { chipClassName, healthChips, showInferenceNav } from '@/utils/platform'

import FrankaLogo from './running_girl.svg?react'

type FrankaLinkProps = Omit<NavLinkProps, 'className'>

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
  const rootData = useRouteLoaderData<{ platform: PlatformStatus }>('root')
  const platform = usePlatform(rootData?.platform ?? EMPTY_PLATFORM)
  const chips = healthChips(platform)

  return (
    <header className='bg-franka-blue-600 flex w-full flex-row items-center justify-start gap-10 px-10 py-6 select-none'>
      <FrankaLogo className='h-8 w-8 fill-white' />
      <FrankaLink to='/collect'>COLLECT DATA</FrankaLink>
      <FrankaLink to='/episodes'>EPISODES</FrankaLink>
      {showInferenceNav(platform) && <FrankaLink to='/inference'>INFERENCE</FrankaLink>}
      <div className='ms-auto flex items-center gap-3'>
        {chips.map((chip) => (
          <div key={chip.id} className='flex items-center gap-2' title={chip.title}>
            <span className='text-adriatic-300 text-sm font-bold'>{chip.label}</span>
            <span className={chipClassName(chip.tone)}>{chip.value}</span>
            {/* Availability dot, kept from today's header (Header/index.tsx:88-97):
                green = the unit answered, red = the unit reported an error. This is a
                different question from the chip tone, which shows *what* the unit said. */}
            <span
              className={clsx('h-2.5 w-2.5 rounded-full', chip.ok ? 'bg-positive' : 'bg-negative')}
              title={chip.ok ? `${chip.label} reachable` : chip.title}
            />
          </div>
        ))}
      </div>
    </header>
  )
}
