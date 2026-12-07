import cv2
import numpy as np
import os
import argparse
from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions  # type: ignore
from sensor_msgs.msg import Image   # type: ignore
from cv_bridge import CvBridge  # type: ignore
from rclpy.serialization import deserialize_message  # type: ignore


def bag_to_video(bag_path, topic, output_file, fps=30):
    print(f"🎬 Converting topic '{topic}' from bag:\n  {bag_path}")

    bridge = CvBridge()
    storage_options = StorageOptions(uri=bag_path, storage_id='sqlite3')
    converter_options = ConverterOptions(
        input_serialization_format='cdr',
        output_serialization_format='cdr'
    )

    # --- Estimate mean real frame rate ---
    reader = SequentialReader()
    reader.open(storage_options, converter_options)

    timestamps = []
    while reader.has_next():
        topic_name, data, t = reader.read_next()
        if topic_name == topic:
            timestamps.append(t)

    if len(timestamps) >= 2:
        dts = np.diff(timestamps) * 1e-9
        fps_real = 1.0 / np.mean(dts)
        fps = min(fps_real, 30.0)
        print(f"📊 Mean Real Frame Rate: {fps_real:.2f} Hz (used {fps:.2f} Hz)")
    else:
        fps = fps  # fallback to the passed value
        print(f"⚠️ Few frames, using default fps: {fps:.2f} Hz")

    # Reopen the reader to read the data again
    reader = SequentialReader()
    reader.open(storage_options, converter_options)

    writer = None
    frame_count = 0

    while reader.has_next():
        (topic_name, data, t) = reader.read_next()

        if topic_name != topic:
            continue
        
        img_msg = deserialize_message(data, Image)
        frame = bridge.imgmsg_to_cv2(img_msg, desired_encoding='bgr8')

        if writer is None:
            height, width, _ = frame.shape
            writer = cv2.VideoWriter(
                output_file,
                cv2.VideoWriter_fourcc(*'mp4v'),
                fps,
                (width, height)
            )

        writer.write(frame)
        frame_count += 1

    if writer:
        writer.release()
        print(f"✅ Video saved as {output_file} ({frame_count} frames)")
    else:
        print("⚠️ No frames found for the specified topic.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Convert a rosbag to video.")
    parser.add_argument("--test_case", required=True, help="Test case number (e.g. 3 or 4)")
    parser.add_argument("--run", default=None, help="Run folder name (if not specified, use the latest)")
    parser.add_argument("--topic", default="left", choices=["left", "right"], help="Camera to convert")
    parser.add_argument("--fps", type=int, default=30, help="Video frame rate")
    args = parser.parse_args()

    # Base path
    base_dir = os.path.expanduser("~/grasp_ws/real/video_logs")
    case_dir = os.path.join(base_dir, args.test_case)

    # Finds the latest run if not specified
    if args.run is None:
        runs = sorted(os.listdir(case_dir))
        if not runs:
            raise RuntimeError(f"No rosbag found in {case_dir}")
        run_dir = os.path.join(case_dir, runs[-1])
    else:
        run_dir = os.path.join(case_dir, args.run)

    topic_name = f"/{args.topic}/camera/image_raw"
    output_name = f"{args.topic}_TC{args.test_case}.mp4"
    output_path = os.path.join(run_dir, output_name)

    bag_to_video(run_dir, topic_name, output_path, fps=args.fps)