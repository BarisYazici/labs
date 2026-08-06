import type paths from '@/api/data-collection/types'

import compareDeviceDirectionNames from './compareDeviceDirectionNames'
import mapKnownDeviceName from './mapKnownDeviceNames'
import snakeCaseToTitleCase from './snakeCaseToTitleCase'

type ApiDevice = paths.components['schemas']['DeviceResponse']

export type ShapedCamera = {
  name: string
  id: string
  status: ApiDevice['status']
  type: 'ZED_CAMERA' | 'REALSENSE_CAMERA'
  wsUrl?: string
}

export type ShapedDevice = {
  name: string
  id: string
  status: ApiDevice['status']
  type: ApiDevice['type']
}

export type ShapedDevices = {
  cameras: ShapedCamera[]
  teleop: ShapedDevice[]
  robots: ShapedDevice[]
}

type ShapeDevicesOptions = {
  url?: URL
  excludeIds?: readonly string[]
}

export type ShapedCameraWithWs = ShapedCamera & { wsUrl: string }

export function shapeDevices(
  devices: ApiDevice[],
  options: { url: URL; excludeIds?: readonly string[] },
): Omit<ShapedDevices, 'cameras'> & { cameras: ShapedCameraWithWs[] }
export function shapeDevices(devices: ApiDevice[], options?: ShapeDevicesOptions): ShapedDevices
export function shapeDevices(devices: ApiDevice[], options?: ShapeDevicesOptions): ShapedDevices {
  const exclude = new Set(options?.excludeIds ?? [])
  const filtered = devices.filter((device) => !exclude.has(device.id))

  const cameras = filtered
    .filter((device) => device.type.includes('CAMERA'))
    .map((device) => ({
      ...shapeDevice(device),
      type: device.type as 'ZED_CAMERA' | 'REALSENSE_CAMERA',
      ...(options?.url ? { wsUrl: `${options.url.href}api/v1/ws/cameras/${device.id}` } : {}),
    }))
    .toSorted((a, b) => compareDeviceDirectionNames(a.id, b.id))

  const teleop = filtered
    .filter((device) => device.type === 'TELEOP_ROBOT')
    .map(shapeDevice)
    .toSorted((a, b) => compareDeviceDirectionNames(a.id, b.id))

  const robots = filtered
    .filter((device) => device.type === 'ROBOT_OBSERVER')
    .map(shapeDevice)
    .toSorted((a, b) => compareDeviceDirectionNames(a.id, b.id))

  return { cameras, teleop, robots }
}

/**
 * Drop device sections that have no devices at all.
 *
 * A section heading over an empty grid reads as "these devices are missing"; on a
 * rig that declares none (fr3_mobile_duo has no cameras) the honest render is no
 * section. A rig that declares devices which are merely OFFLINE still shows them,
 * because those entries are present in the list.
 */
export function visibleDeviceSections<T>(sections: Array<[string, T[]]>): Array<[string, T[]]> {
  return sections.filter(([, devices]) => devices.length > 0)
}

function shapeDevice(device: ApiDevice): ShapedDevice {
  return {
    name: mapKnownDeviceName(device.id) ?? snakeCaseToTitleCase(device.id),
    id: device.id,
    status: device.status,
    type: device.type,
  }
}

export default shapeDevices
