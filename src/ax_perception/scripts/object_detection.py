#!/usr/bin/env python3
"""C1 영상 기반 YOLO 검출. Gazebo 정답·물체 pose를 읽지 않는다.

Detection2DArray는 픽셀 관측이다. 물리 물체 ID·3D 위치·입고 완료를 선언하지 않는다.
"""
import argparse
from collections import Counter
from copy import deepcopy
import math
import os
from pathlib import Path
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data as SENSOR
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import Image
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from vision_msgs.msg import Detection2DArray, Detection2D, ObjectHypothesisWithPose
from sensor_processing import checked_image, stamp

LATEST_IMAGE = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


def bgr_image(message):
    checked_image(message)
    channels = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4, 'mono8': 1}[message.encoding]
    data = np.ndarray((message.height, message.width, channels), dtype='u1', buffer=message.data,
                      strides=(message.step, channels, 1))
    code = {'rgb8': cv2.COLOR_RGB2BGR, 'rgba8': cv2.COLOR_RGBA2BGR,
            'bgra8': cv2.COLOR_BGRA2BGR, 'mono8': cv2.COLOR_GRAY2BGR}
    if message.encoding == 'mono8':
        data = data[:, :, 0]
    return cv2.cvtColor(data, code[message.encoding]) if message.encoding in code else data.copy()


def detection_message(header, boxes, scores, classes, names):
    result = Detection2DArray(header=deepcopy(header))
    for (x, y, width, height), score, category in zip(boxes, scores, classes):
        item = Detection2D(header=deepcopy(header))
        item.bbox.center.position.x, item.bbox.center.position.y = float(x), float(y)
        item.bbox.size_x, item.bbox.size_y = float(width), float(height)
        hypothesis = ObjectHypothesisWithPose()
        hypothesis.hypothesis.class_id = str(names[int(category)])
        hypothesis.hypothesis.score = float(score)
        item.results.append(hypothesis)
        # id는 비워 둔다. 클래스가 같다는 사실만으로 같은 물체라고 추정하지 않는다.
        result.detections.append(item)
    return result


class ObjectDetection(Node):
    def __init__(self, weights):
        super().__init__('object_detection')
        from ultralytics import YOLO, settings
        import torch
        settings.update({key: False for key in ('sync', 'clearml', 'comet', 'dvc', 'mlflow', 'raytune', 'tensorboard', 'wandb')})
        self.model = YOLO(str(weights.resolve()))
        robot = self.get_namespace().rstrip('/').split('/')[-1]
        defaults = {'input_topic': 'sensors/front_rgb/processed/image_raw',
                    'camera_frame': robot + '/front_rgb_optical_frame',
                    'confidence': .25, 'max_age_s': .5, 'max_wall_age_s': 2.,
                    'max_rate_hz': 2., 'imgsz': 320, 'max_detections': 300, 'cpu_threads': 2,
                    'device': 'cpu'}
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.cfg = {key: self.get_parameter(key).value for key in defaults}
        if (not 0 < self.cfg['confidence'] <= 1 or self.cfg['imgsz'] < 32
                or not 1 <= self.cfg['max_detections'] <= 300 or not 1 <= self.cfg['cpu_threads'] <= 8
                or not all(math.isfinite(self.cfg[key]) and self.cfg[key] > 0
                           for key in ('max_age_s', 'max_wall_age_s', 'max_rate_hz'))):
            raise ValueError('Invalid detector parameters')
        torch.set_num_threads(self.cfg['cpu_threads'])
        device = torch.device(self.cfg['device'])
        if device.type not in ('cpu', 'cuda'):
            raise ValueError('C1 device must be cpu or a CUDA device')
        if device.type == 'cuda' and (not torch.cuda.is_available()
                                      or (device.index or 0) >= torch.cuda.device_count()):
            raise ValueError(f'C1 CUDA device {device} is unavailable in this Python environment')
        self.device = str(device)
        # 수신 시작 전에 predictor 생성·모델 복사·워밍업을 끝낸다.
        # 첫 영상 처리 중 초기화가 길어져 결과가 만료되는 일을 피한다.
        self.model.predict(source=np.zeros((self.cfg['imgsz'], self.cfg['imgsz'], 3), dtype=np.uint8),
                           imgsz=self.cfg['imgsz'], conf=self.cfg['confidence'], device=self.device,
                           max_det=self.cfg['max_detections'], verbose=False)
        self.lock, self.stop_event = threading.Lock(), threading.Event()
        self.frame_ready = threading.Event()
        self.latest, self.last_stamp, self.clock_previous = None, -1., 0.
        self.received, self.inferred, self.reason, self.latency_ms = 0., 0., 'No input', 0.
        self.epoch = 0
        self.counts = Counter()
        self.output = self.create_publisher(Detection2DArray, 'perception/detections', SENSOR)
        self.health = self.create_publisher(DiagnosticArray, 'perception/detection_health', 10)
        self.create_subscription(Image, self.cfg['input_topic'], self.receive, LATEST_IMAGE)
        self.create_timer(.5, self.report, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.worker = threading.Thread(target=self.inference, daemon=True)
        self.worker.start()

    def _observe_clock(self, now):
        if now < self.clock_previous:
            self.epoch += 1
            self.last_stamp, self.latest = -1., None
            self.inferred = 0.
            self.reason = 'ROS clock restarted'
            self.counts['clock_resets'] += 1
        self.clock_previous = now

    def receive(self, message):
        measured = stamp(message)
        with self.lock:
            now = self.get_clock().now().nanoseconds * 1e-9
            self._observe_clock(now)
            self.received = time.monotonic()
            if now <= 0 or measured <= 0 or measured <= self.last_stamp or not (-.05 <= now - measured <= self.cfg['max_age_s']):
                self.reason = 'Rejected image timestamp'
                self.counts['rejected_timestamps'] += 1
                return
            if message.header.frame_id != self.cfg['camera_frame']:
                self.reason = 'Rejected image frame'
                self.counts['rejected_frames'] += 1
                return
            try:
                checked_image(message)
            except ValueError as error:
                self.reason = str(error)
                self.counts['rejected_payloads'] += 1
                return
            if self.latest is not None:
                self.counts['superseded_images'] += 1
            self.last_stamp, self.latest = measured, (self.epoch, message, self.received)
            self.frame_ready.set()

    def inference(self):
        import torch
        # 백그라운드 추론 스레드에도 CPU 스레드 수를 명시한다.
        torch.set_num_threads(self.cfg['cpu_threads'])
        while not self.stop_event.is_set():
            self.frame_ready.wait()
            if self.stop_event.is_set():
                return
            start = time.monotonic()
            with self.lock:
                self._observe_clock(self.get_clock().now().nanoseconds * 1e-9)
                sample, self.latest = self.latest, None
                self.frame_ready.clear()
            if sample is not None:
                epoch, message, received = sample
                try:
                    if not self._can_use(epoch, message, received):
                        continue
                    results = self.model.predict(source=bgr_image(message), imgsz=self.cfg['imgsz'],
                        conf=self.cfg['confidence'], device=self.device,
                        max_det=self.cfg['max_detections'], verbose=False)[0]
                    boxes = results.boxes.cpu()
                    detections = detection_message(message.header, boxes.xywh.numpy(),
                                                   boxes.conf.numpy(), boxes.cls.numpy(), results.names)
                    with self.lock:
                        if self._current_result(epoch, message, received):
                            self.output.publish(detections)
                            self.inferred, self.reason = time.monotonic(), 'Inference ready'
                            self.latency_ms = (time.monotonic() - start) * 1000
                            self.counts['published_frames'] += 1
                except Exception as error:
                    with self.lock:
                        if epoch == self.epoch:
                            self.reason = 'Inference error: ' + str(error)
                            self.counts['inference_errors'] += 1
            self.stop_event.wait(max(.01, 1 / self.cfg['max_rate_hz'] - (time.monotonic() - start)))

    def _can_use(self, epoch, message, received):
        with self.lock:
            return self._current_result(epoch, message, received)

    def _current_result(self, epoch, message, received):
        if self.stop_event.is_set():
            return False
        now = self.get_clock().now().nanoseconds * 1e-9
        self._observe_clock(now)
        if epoch != self.epoch:
            return False
        if (not -.05 <= now - stamp(message) <= self.cfg['max_age_s']
                or not 0 <= time.monotonic() - received <= self.cfg['max_wall_age_s']):
            self.reason = 'Inference result expired'
            self.counts['expired_images'] += 1
            return False
        return True

    def report(self):
        with self.lock:
            stamp_time = self.get_clock().now()
            self._observe_clock(stamp_time.nanoseconds * 1e-9)
            now, reason = time.monotonic(), self.reason
            stale = now - self.received > 2 or now - self.inferred > 2
            status = DiagnosticStatus(name=self.get_namespace() + '/C1', hardware_id=self.get_namespace(),
                level=DiagnosticStatus.STALE if stale else DiagnosticStatus.OK if reason == 'Inference ready' else DiagnosticStatus.ERROR,
                message=reason, values=[KeyValue(key='inference_wall_ms', value=str(self.latency_ms)),
                                        KeyValue(key='device', value=self.device),
                                        *(KeyValue(key=key, value=str(total))
                                          for key, total in sorted(self.counts.items()))])
        message = DiagnosticArray(status=[status])
        message.header.stamp = stamp_time.to_msg()
        self.health.publish(message)

    def close(self):
        self.stop_event.set()
        self.frame_ready.set()
        self.worker.join(timeout=10)
        self.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--weights', type=Path, required=True)
    args = parser.parse_args(remove_ros_args()[1:])
    if not args.weights.is_file():
        parser.error('Trained weights not found; run tools/train_box_detector.py first')
    os.environ['YOLO_CONFIG_DIR'] = str(args.weights.resolve().parent / '.config')
    rclpy.init()
    node = None
    try:
        node = ObjectDetection(args.weights)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
