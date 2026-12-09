#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from __future__ import annotations

import csv
import os
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rosidl_runtime_py.utilities import get_message
from message_filters import Subscriber, ApproximateTimeSynchronizer


def has_header_field(msg_class) -> bool:
    """
    Check if a ROS 2 message class has a 'header' field.
    """
    try:
        # In ROS 2 Python, message classes have _fields_and_field_types
        fields = msg_class.get_fields_and_field_types()
        return 'header' in fields
    except Exception:
        return False


class TopicSyncLogger(Node):
    def __init__(self):
        super().__init__('sf')

        # You can set log level via CLI:
        # ros2 run ... --ros-args --log-level sf:=debug
        self.get_logger().info("Node initialized")

        # --- topics of interest ---
        # [sfitc_tez değişikliği] Liste ve bekleme süresi parametre yapıldı. Varsayılanlar orijinal
        # değerler; ZED wrapper v5.5 sol görüntüyü `left/color/rect/image` adıyla yayınladığı için
        # pipeline.yaml listeyi kendisi veriyor.
        self.declare_parameter('topics', [
            # '/ArdicLabs/Arnav/Gnss_Ins_data',
            # '/imu/data',
            '/velodyne_points',
            # '/zed/zed_node/depth/camera_info',
            '/zed/zed_node/depth/depth_registered',
            '/zed/zed_node/left/camera_info',
            '/zed/zed_node/left/image_rect_color',
            '/cumulative_origin_point_cloud',
            '/odometry/filtered',
            # '/zed/zed_node/point_cloud/cloud_registered',
        ])
        self.declare_parameter('wait_timeout_sec', 20.0)
        self.topic_allowlist = list(self.get_parameter('topics').value)

        # ---- NEW: wait for allowlist topics to appear before discovery ----
        # Set require_all=True if you want to wait until *all* appear.
        # Set timeout_sec=None to wait forever (not recommended).
        self.wait_for_allowlist_topics(
            require_all=True,
            timeout_sec=float(self.get_parameter('wait_timeout_sec').value),
            poll_hz=5.0)

        # Discover topics and their message classes (unchanged)
        self.topics = self.discover_topics()
        if not self.topics:
            self.get_logger().warn("No suitable topics found for synchronization.")

        # CSV logging setup
        log_dir = os.path.expanduser("./logs")
        os.makedirs(log_dir, exist_ok=True)
        log_filename = os.path.join(
            log_dir,
            f"topic_stats_{time.strftime('%Y%m%d_%H%M%S')}.csv"
        )
        self.log_file = open(log_filename, 'w', newline='')
        self.csv_writer = csv.writer(self.log_file)

        self.csv_writer.writerow([
            'Timestamp',
            *[topic for topic, _ in self.topics],
            'total_processing_time_ms',
            'Timestamp_Variance_sec',
        ])

        self.get_logger().info(f"CSV log file generated at: {log_filename}")

        # message_filters subscribers + synchronizer
        self.subscribers = []
        self.synced_publishers = []   # aligned with subscribers order
        self.pub_topics = []          # aligned with subscribers order

        for topic, msg_class in self.topics:
            sub = Subscriber(self, msg_class, topic)
            self.subscribers.append(sub)
            self.get_logger().info(f"Subscriber added: {topic}: {msg_class}")

            # Publisher for republishing synced streams
            synced_topic = "/synced" + topic  # topic already begins with '/'
            pub = self.create_publisher(msg_class, synced_topic, 10)
            self.synced_publishers.append(pub)
            self.pub_topics.append(synced_topic)
            self.get_logger().info(f"Publisher added: {synced_topic}: {msg_class}")

        if self.subscribers:
            self.ats = ApproximateTimeSynchronizer(
                self.subscribers,
                queue_size=10000,
                slop=2.0
            )
            self.ats.registerCallback(self.synchronized_callback)
        else:
            self.ats = None
            self.get_logger().warn("No subscribers created; synchronizer not initialized.")

        # For debug interval logging
        self.last_time = self.get_clock().now()

        # [sfitc_tez değişikliği] Her topic'te en son yayınlanan zaman damgası (monoton çıkış için).
        self.last_published_stamps = [None] * len(self.subscribers)
        self.skipped_out_of_order = 0

    # ---------------- NEW helper ----------------
    def wait_for_allowlist_topics(self, require_all: bool = True, timeout_sec: float | None = 20.0, poll_hz: float = 5.0):
        """
        Wait until allowlisted topics are visible in get_topic_names_and_types().

        - require_all=True: wait until *all* allowlisted topics appear (or timeout)
        - require_all=False: wait until *any* allowlisted topic appears (or timeout)
        - timeout_sec=None: wait forever
        """
        start = time.time()
        poll_period = 1.0 / max(poll_hz, 0.1)

        missing_prev = None

        while True:
            discovered = {name for (name, _) in self.get_topic_names_and_types()}
            missing = [t for t in self.topic_allowlist if t not in discovered]

            if require_all:
                ready = (len(missing) == 0)
            else:
                ready = (len(missing) < len(self.topic_allowlist))

            if ready:
                if require_all:
                    self.get_logger().info("All allowlisted topics are now discoverable.")
                else:
                    self.get_logger().info("At least one allowlisted topic is now discoverable.")
                return

            # Log only when the missing set changes (to avoid spam)
            if missing != missing_prev:
                self.get_logger().warn(f"Waiting for topics to appear: {missing}")
                missing_prev = missing

            if timeout_sec is not None and (time.time() - start) >= timeout_sec:
                self.get_logger().warn(
                    f"Timeout ({timeout_sec}s) while waiting for allowlist topics. "
                    f"Proceeding with whatever is available. Missing: {missing}"
                )
                return

            # Let rclpy process discovery updates
            rclpy.spin_once(self, timeout_sec=poll_period)

    def discover_topics(self):
        """
        Discover all topics with a 'header' field and import their message classes.
        """
        topics = []
        discovered = self.get_topic_names_and_types()
        self.get_logger().info("Found topics and their types:")

        for topic_name, type_list in discovered:
            self.get_logger().info("\t" + topic_name)
            if topic_name not in self.topic_allowlist:
                continue

            if not type_list:
                continue

            msg_type_str = type_list[0]  # Take the first type, e.g. 'sensor_msgs/msg/Image'

            try:
                msg_class = get_message(msg_type_str)
            except Exception as e:
                self.get_logger().warn(f"{topic_name}: failed to import {msg_type_str}: {e}")
                continue

            if not has_header_field(msg_class):
                self.get_logger().warn(f"{topic_name}: [No header field on topic]")
                continue

            self.get_logger().info(f"{topic_name}: {msg_class}")
            topics.append((topic_name, msg_class))

        return topics

    @staticmethod
    def _stamp_to_sec(stamp) -> float:
        """
        Convert builtin_interfaces/Time to float seconds.
        """
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    def synchronized_callback(self, *msgs):
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds / 1e9
        self.get_logger().debug(f"synchronized_callback: {dt}")
        self.last_time = now

        # Record start time for the entire callback
        total_start_time = time.time()

        # [sfitc_tez değişikliği] Python ApproximateTimeSynchronizer, eşleşmeden sonra yalnızca
        # eşleşen mesajları siler. Kuyrukta kalan eski mesajlar sonradan eşleşip geriye giden
        # damgalarla yayınlanıyordu. RTAB-Map'in C++ senkronizatörü bunları reddettiği için
        # neredeyse hiç odometri üretmiyordu. Herhangi bir topic'te daha önce yayınlanandan
        # eski/aynı damga taşıyan set atlanır. Eşleştirme mantığı ve slop değişmedi.
        stamps_now = [self._stamp_to_sec(m.header.stamp) for m in msgs]
        if any(last is not None and s <= last
               for s, last in zip(stamps_now, self.last_published_stamps)):
            self.skipped_out_of_order += 1
            if self.skipped_out_of_order % 50 == 1:
                self.get_logger().info(
                    f"Sırası bozuk set atlandı (toplam {self.skipped_out_of_order})")
            return
        self.last_published_stamps = stamps_now

        # ---- publish the synced set ----
        # msgs are aligned with self.subscribers order, so publish in same index order
        for i, msg in enumerate(msgs):
            try:
                self.synced_publishers[i].publish(msg)
            except Exception as e:
                # keep going; don't break sync callback
                self.get_logger().warn(f"Failed to publish on {self.pub_topics[i]}: {e}")

        # ---- compute timestamp stats / CSV ----
        timestamps = []
        for msg in msgs:
            # assumes msg.header exists (we filtered by header)
            timestamps.append(self._stamp_to_sec(msg.header.stamp))

        total_processing_time_ms = (time.time() - total_start_time) * 1000.0

        # CSV log
        self.csv_writer.writerow([
            time.time(),  # system timestamp
            *timestamps,
            total_processing_time_ms,
            float(np.var(timestamps)) if len(timestamps) > 0 else 0.0,
        ])
        self.log_file.flush()

    def destroy_node(self):
        # Close file on shutdown
        try:
            if hasattr(self, 'log_file') and self.log_file:
                self.log_file.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = TopicSyncLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
