from pathlib import Path
from typing import Any

import ffmpeg
import numpy as np
from loguru import logger

# Station recording publishes 640x360 (config_zed_camera.yml HD720 grab / CUSTOM / 2.0
# downscale). A sub-360p frame means the camera config regressed (e.g. back to a NATIVE/4.0
# 320x180 grab) -- fail loud at export instead of silently baking a low-res dataset.
MIN_EXPORT_VIDEO_HEIGHT = 360


class LeRobotVideoWriter:
    """Handles writing video files in the LeRobot directory structure.

    This class creates the appropriate directory hierarchy and writes MP4 video files
    for each camera and episode, organizing them by chunk and camera name.


    """

    def __init__(self, output_dir: Path) -> None:
        """Initialize the LeRobotVideoWriter with the base output directory.

        Args:
            output_dir: Base output directory for LeRobot dataset
        """
        self.videos_dir: Path = output_dir / "videos"
        self.videos_dir.mkdir(parents=True, exist_ok=True)

    def encode_frames_as_video(
        self,
        frames: list[Any],
        fps: float,
        camera_name: str,
        episode_index: int,
        chunk_index: int = 0,
    ) -> Path:
        """Encode synchronised BGR frames into a proper MP4 container at exact ``fps``.

        One frame per dataset row, so the video's pts (i/fps) line up 1:1 with the
        parquet ``timestamp`` column — which is what LeRobot needs to seek frames by
        timestamp. Writing a real MP4 (moov + faststart) instead of a raw H.264
        elementary stream is what fixes LeRobot's "maximum pts value is unknown".

        Args:
            frames: ordered list of HxWx3 BGR uint8 arrays (one per synchronised sample)
            fps: dataset frame rate (matches the parquet timestamp grid)
            camera_name: LeRobot video feature name (e.g. observation.images.wrist)
            episode_index / chunk_index: dataset layout indices

        Returns:
            Path to the written .mp4
        """
        if not frames:
            raise ValueError(f"No frames to encode for {camera_name} episode {episode_index}")

        camera_dir: Path = self.videos_dir / f"chunk-{chunk_index:03d}" / camera_name
        camera_dir.mkdir(parents=True, exist_ok=True)
        video_file: Path = camera_dir / f"episode_{episode_index:06d}.mp4"

        height, width = frames[0].shape[:2]
        if height < MIN_EXPORT_VIDEO_HEIGHT:
            raise ValueError(
                f"{camera_name} frames are {width}x{height}; expected height >= {MIN_EXPORT_VIDEO_HEIGHT}. "
                "Station recording must publish 640x360 (config_zed_camera.yml pub_resolution CUSTOM /2.0)."
            )
        process = (
            ffmpeg.input("pipe:", format="rawvideo", pix_fmt="bgr24", s=f"{width}x{height}", r=fps)
            .output(
                str(video_file),
                vcodec="libx264",
                pix_fmt="yuv420p",  # LeRobot standard; broadly decodable
                r=fps,
                crf=20,
                preset="veryfast",
                **{"movflags": "+faststart"},
            )
            .overwrite_output()
            .global_args("-loglevel", "error")
            .run_async(pipe_stdin=True)
        )
        for frame in frames:
            process.stdin.write(np.ascontiguousarray(frame, dtype=np.uint8).tobytes())
        process.stdin.close()
        retcode = process.wait()
        if retcode != 0:
            raise RuntimeError(f"ffmpeg failed encoding {video_file} (exit {retcode})")

        logger.info(f"Encoded {len(frames)} frames -> {video_file} @ {fps} Hz")
        return video_file
