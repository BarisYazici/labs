import { describe, expect, it } from 'vitest'

import { visibleDeviceSections } from './shapeDevices'

describe('visibleDeviceSections', () => {
  it('drops the Cameras section on a camera-less rig', () => {
    const sections: Array<[string, Array<{ id: string }>]> = [
      ['Teleoperation', [{ id: 'left_arm' }]],
      ['Cameras', []],
      ['Robots', [{ id: 'left_robot' }]],
    ]
    expect(visibleDeviceSections(sections).map(([title]) => title)).toEqual(['Teleoperation', 'Robots'])
  })

  it('keeps every section on fr3_droid, which declares cameras', () => {
    const sections: Array<[string, Array<{ id: string }>]> = [
      ['Teleoperation', [{ id: 'fr3_arm' }]],
      ['Cameras', [{ id: 'exterior_1' }]],
      ['Robots', [{ id: 'fr3_robot' }]],
    ]
    expect(visibleDeviceSections(sections)).toHaveLength(3)
  })

  it('keeps a section whose devices are all OFFLINE — present but unhealthy is not absent', () => {
    expect(visibleDeviceSections([['Cameras', [{ id: 'exterior_1' }]]])).toHaveLength(1)
  })
})
