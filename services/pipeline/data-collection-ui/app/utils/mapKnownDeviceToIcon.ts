import { Brackets, Gamepad2, Headset, Rotate3d, Video } from 'lucide-react'

export default function mapKnownDeviceToIcon(id: string) {
  switch (id) {
    case 'vr_headset':
      return Headset
    case 'left_arm':
    case 'right_arm':
    case 'fr3_arm':
      return Gamepad2
    case 'left_gripper':
    case 'right_gripper':
    case 'fr3_gripper':
      return Brackets
    case 'franka_robot_left':
    case 'franka_robot_right':
    case 'fr3_robot':
      return Rotate3d
    case 'head_camera':
    case 'wrist_camera_left':
    case 'wrist_camera_right':
    case 'exterior_1':
    case 'exterior_2':
    case 'wrist':
      return Video
    default:
      return null
  }
}
