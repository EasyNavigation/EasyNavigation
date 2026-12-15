# Copyright 2025 Intelligent Robotics Lab
#
# This file is part of the project Easy Navigation (EasyNav in short)
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import sys
import time

from rclpy.executors import ExternalShutdownException

from ros2cli.node.strategy import add_arguments
from ros2cli.verb import VerbExtension

from ..controller.ros_controllers import LogReader


class TimeStatsVerb(VerbExtension):
    """Print Time stats info for a given duration."""

    def add_arguments(self, parser, cli_name):
        add_arguments(parser)
        parser.add_argument('--duration', type=float, default=5000.0, help='Seconds to run')
        parser.add_argument(
            '--namespace', type=str, default=None,
            help='ROS namespace of the EasyNav instance to read stats from (e.g. '
                 '"robot_1"). Defaults to auto-discovering the most recently modified '
                 '/tmp/easynav*.log; only needed when more than one EasyNav instance '
                 'is running on this host.')

    def main(self, *, args):
        try:
            log_reader = LogReader(namespace=args.namespace)

            t_end = time.time() + args.duration
            while time.time() < t_end:
                rows = log_reader.poll_time_stats_log()
                sys.stdout.write('\033[1;1H\033[J')
                sys.stdout.write('EasyNav Navigation Control Info:\n\n')
                sys.stdout.write(LogReader.rows2text(rows))
                sys.stdout.flush()
                time.sleep(0.5)

        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            sys.stdout.write('\n')
            sys.stdout.flush()
        return 0
