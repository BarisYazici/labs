import { CircleQuestionMark } from 'lucide-react'

import Container from '@/components/Container'
import mapKnownDeviceToIcon from '@/utils/mapKnownDeviceToIcon'
import { visibleDeviceSections } from '@/utils/shapeDevices'
import snakeCaseToTitleCase from '@/utils/snakeCaseToTitleCase'

import Device from './Device'
import type { DeviceStatus, DeviceStatusSeverity, DeviceType } from './types'

const STATUS_TO_SEVERITY: Record<DeviceStatus, DeviceStatusSeverity> = {
  UNKNOWN: 'unknown',
  ONLINE: 'positive',
  OFFLINE: 'negative',
  ERROR: 'negative',
}

type SectionLabels = Record<AcceptedKeys, string>

const DEFAULT_SECTION_LABELS: SectionLabels = {
  teleop: 'Teleoperation',
  cameras: 'Cameras',
  robots: 'Robots',
}

type AcceptedKeys = 'robots' | 'cameras' | 'teleop'

type StatusDevices = {
  [x in AcceptedKeys]: Array<{
    name: string
    id: string
    type: DeviceType
    status: DeviceStatus
  }>
}

type SystemStatusProps = StatusDevices & {
  sectionLabels?: Partial<SectionLabels>
  workflowState?: string | null
  healthAvailable?: boolean
}

// A typed tuple, not a widening `as` cast on the array literal: this keeps each
// [title, devices] pair checked against StatusDevices' actual element type, so
// swapping a label/array pair (or handing it a mismatched device list) is still a
// compile error.
type DeviceSection = [string, StatusDevices[AcceptedKeys][number][]]

export default function SystemStatus({
  cameras,
  teleop,
  robots,
  sectionLabels,
  workflowState,
  healthAvailable = true,
}: SystemStatusProps) {
  const labels = { ...DEFAULT_SECTION_LABELS, ...sectionLabels }

  const sections: DeviceSection[] = [
    [labels.teleop, teleop],
    [labels.cameras, cameras],
    [labels.robots, robots],
  ]

  return (
    <Container spacing='compact' title='System status'>
      {(workflowState || !healthAvailable) && (
        <div className='mb-2 flex flex-row flex-wrap items-center gap-x-4 gap-y-1'>
          {workflowState && (
            <div className='flex flex-row items-center gap-2'>
              <span className='text font-bold'>Coordinator</span>
              <span className='action bg-pastel-grey-300 rounded-sm px-2 py-0.5'>
                {snakeCaseToTitleCase(workflowState)}
              </span>
            </div>
          )}
          {!healthAvailable && <span className='text text-adriatic-200'>Device health unavailable</span>}
        </div>
      )}
      <div className='screen:gap-9 flex flex-row gap-5'>
        {visibleDeviceSections(sections).map(([title, devices]) => (
          <div key={title} className='screen:gap-3 flex h-full w-full flex-col gap-2'>
            <span className='text font-bold'>{title}</span>
            <div className='grid h-full w-full grid-flow-row grid-cols-2 gap-2'>
              {devices.map((device) => (
                <Device
                  Icon={mapKnownDeviceToIcon(device.id) ?? CircleQuestionMark}
                  key={device.id}
                  name={device.name}
                  status={STATUS_TO_SEVERITY[device.status]}
                />
              ))}
            </div>
          </div>
        ))}
      </div>
    </Container>
  )
}
