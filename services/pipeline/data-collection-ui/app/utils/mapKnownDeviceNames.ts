const KNOWN_DEVICE_NAMES: Record<string, string> = {
  left_arm: 'Arm Left',
  left_gripper: 'Gripper Left',
  right_arm: 'Arm Right',
  right_gripper: 'Gripper Right',
  head_camera: 'Camera Head',
  wrist_camera_left: 'Camera Left Wrist',
  wrist_camera_right: 'Camera Right Wrist',
  franka_robot_left: 'FR3 Left',
  franka_robot_right: 'FR3 Right',
  fr3_arm: 'FR3 Arm',
  fr3_gripper: 'FR3 Gripper',
  fr3_robot: 'FR3 Robot',
  exterior_1: 'Camera Exterior 1',
  exterior_2: 'Camera Exterior 2',
  wrist: 'Camera Wrist',
  vr_headset: 'VR Headset',
} as const

export default function mapKnownDeviceName(name: string): string | undefined {
  return KNOWN_DEVICE_NAMES[name]
}
