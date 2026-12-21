#!/usr/bin/env python3
# -*- coding: utf-8 -*-

# Copyright 2020 TIER IV, Inc. All rights reserved.
#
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


import os
import rclpy
import signal
import subprocess
import time
import json

from argparse import ArgumentParser
from glob import glob
from lifecycle_controller import LifecycleController
from openscenario_preprocessor_msgs.srv import CheckDerivativeRemained
from openscenario_preprocessor_msgs.srv import Derive
from openscenario_preprocessor_msgs.srv import Load
from openscenario_preprocessor_msgs.srv import SetParameter
from openscenario_utility.conversion import convert
from pathlib import Path
from rclpy.executors import ExternalShutdownException
from shutil import rmtree
from sys import exit
from typing import List
from scenario import Scenario
from scenario import substitute_ros_package


def convert_scenario_to_xosc(scenario: Scenario, output_directory: Path):

    result = []

    if scenario.path.suffix == ".xosc":
        result.append(scenario)

    else:  # == '.yaml' or == '.yml'
        for path in convert(scenario.path, output_directory / scenario.path.stem, False):
            result.append(Scenario(path, scenario.frame_rate))

    return result


class ScenarioTestRunner(LifecycleController):
    """
    Class to test scenarios.

    Attributes
    ----------
    SLEEP_RATE : int
        Time to sleep before next scenario.

    """

    SLEEP_RATE = 1

    def __init__(
        self,  # Arguments are alphabetically sorted
        global_frame_rate: float,
        global_real_time_factor: float,
        global_timeout: int,  # [sec]
        output_directory: Path,
        override_parameters: str,
        record: bool,
        record_option: str,
        record_storage_id: str,
    ):
        """
        Initialize the class ScenarioTestRunner.

        Arguments
        ---------
        global_timeout : int
            If the success or failure of the simulation is not determined even
            after the specified time (seconds) has passed, the simulation is
            forcibly terminated as a failure.

        output_directory : Path
            Output destination directory of the generated file including the
            result file.

        Returns
        -------
        None

        """
        super().__init__(timeout=global_timeout)

        self.global_frame_rate = global_frame_rate
        self.global_real_time_factor = global_real_time_factor
        self.global_timeout = global_timeout

        self.record = record
        self.record_option = record_option
        self.record_storage_id = record_storage_id

        self.output_directory = substitute_ros_package(output_directory)

        if self.output_directory.exists():
            glob_pattern = str(self.output_directory.resolve()) + "/*"
            remove_targets = glob(glob_pattern + "/*")
            for target in remove_targets:
                if os.path.isdir(target):
                    rmtree(target)
                else:
                    os.remove(target)
        self.output_directory.mkdir(parents=True, exist_ok=True)

        self.set_parameters_preprocessor_client = self.create_client(SetParameter,
                                                                     '/simulation/openscenario_preprocessor/set_parameter')

        while not self.set_parameters_preprocessor_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('/simulation/openscenario_preprocessor/set_parameter service not available, waiting again...')

        self.check_preprocessor_client = self.create_client(CheckDerivativeRemained,
                                                            '/simulation/openscenario_preprocessor/check')
        while not self.check_preprocessor_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('/simulation/openscenario_preprocessor/check service not available, waiting again...')

        self.derive_preprocessor_client = self.create_client(Derive,
                                                             '/simulation/openscenario_preprocessor/derive')
        while not self.derive_preprocessor_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('/simulation/openscenario_preprocessor/derive service not available, waiting again...')

        self.load_preprocessor_client = self.create_client(Load,
                                                           '/simulation/openscenario_preprocessor/load')
        while not self.load_preprocessor_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('/simulation/openscenario_preprocessor/load service not available, waiting again...')

        if len(override_parameters) > 0:
            for parameter_name, parameter_value in json.loads(override_parameters).items():
                request = SetParameter.Request()
                request.name = parameter_name
                request.value = str(parameter_value)
                future = self.set_parameters_preprocessor_client.call_async(request)
                rclpy.spin_until_future_complete(self, future, timeout_sec=1.0)
                if future.result() is None:
                    raise RuntimeError('/simulation/openscenario_preprocessor/set_parameter: timeout')


    def spin(self):
        """Run scenario."""
        time.sleep(self.SLEEP_RATE)

        if self.record:
            # `ros2 bag record` is stopped with SIGINT below. `setpriv
            # --pdeathsig` asks the kernel to send the same signal if this
            # process dies before that, or the bag is left unfinalized.
            recorder = subprocess.Popen(
                ["setpriv", "--pdeathsig", "INT"]
                + ["ros2", "bag", "record", "-a", "-o", str(Path(self.current_scenario).with_suffix(""))]
                + (["-s", self.record_storage_id] if self.record_storage_id else [])
                + self.record_option.split(),
                stdout=subprocess.DEVNULL,
            )

        if self.activate_node():
            start = time.time()
            while rclpy.ok():
                if self.get_lifecycle_state() == "inactive":
                    break
                elif ((time.time() - start) > self.global_timeout
                        if self.global_timeout is not None else False):
                    self.get_logger().error("The simulation has timed out. Forcibly inactivate.")
                    self.deactivate_node()
                    break
                else:
                    time.sleep(self.SLEEP_RATE)

        if self.record:
            # If the interval between starting and stopping `ros2 bag record`
            # is too short, it is still booting, and SIGINT does not end the
            # record but just kills the Python interpreter, so the bag is not
            # saved.
            time.sleep(3)
            recorder.send_signal(signal.SIGINT)
            recorder.wait()

    def run_scenario(self, scenario: Scenario):

        # convert t4v2/xosc to xosc
        xosc_scenarios = convert_scenario_to_xosc(scenario, self.output_directory)

        try:
            # post all scenarios to preprocessor
            for xosc_scenario in xosc_scenarios:
                if not self.post_scenario_to_preprocessor(xosc_scenario):
                    raise RuntimeError("Failed to load scenario")

            # derive and run preprocessed scenarios
            preprocessed_scenarios = []
            while self.derivative_remained_on_preprocessor():
                future = self.derive_preprocessor_client.call_async(Derive.Request())
                rclpy.spin_until_future_complete(self, future, timeout_sec=1.0)

                if future.result() is not None:
                    result = Scenario(future.result().path,
                                      future.result().frame_rate)
                    preprocessed_scenarios.append(result)
                else:
                    raise RuntimeError(
                        'Exception while calling service /simulation/openscenario_preprocessor/derive: '
                        + str(future.exception()))

            self.run_preprocessed_scenarios(preprocessed_scenarios)
        finally:
            self.shutdown()
            self.destroy_node()

    def run_preprocessed_scenarios(self, scenarios: List[Scenario]):
        """
        Run all given scenarios.

        Arguments
        ---------
        scenarios : List[Scenario]

        Returns
        -------
        None

        """
        try:
            length = len(scenarios)

            for index, each in enumerate(scenarios):

                self.get_logger().info(
                    "Run "
                    + str(each.path.name)
                    + " ("
                    + str(index + 1)
                    + " of "
                    + str(length)
                    + ")"
                )

                self.configure_node(
                    frame_rate=each.frame_rate,
                    output_directory=self.output_directory,
                    real_time_factor=self.global_real_time_factor,
                    scenario=each.path,
                )

                if self.get_lifecycle_state() == "unconfigured":
                    self.get_logger().error("Failed to configure interpreter")

                else:
                    self.spin()

                self.cleanup_node()

        except (KeyboardInterrupt, ExternalShutdownException):
            self.get_logger().warn("KeyboardInterrupt")
            self.destroy_node()
            rclpy.try_shutdown()
            exit(0)
        except OSError as e:
            self.get_logger().warn("OSError: {}".format(e))
        except Exception as e:
            self.get_logger().error("\x1b[1;31m{}\x1b[0m".format(e))

    # def __del__(self):
    #     pass

    def post_scenario_to_preprocessor(self, scenario: Scenario):

        request = Load.Request()
        request.path = str(scenario.path.absolute())
        request.frame_rate = scenario.frame_rate

        future = self.load_preprocessor_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        if future.result() is not None:
            if future.result().has_succeeded:
                return True
            else:
                self.get_logger().error(
                    'Failed to load scenario: ' + future.result().message)
                return False
        else:
            self.print_debug('Exception while calling service /simulation/openscenario_preprocessor/load: '
                             + str(future.exception()))
            return False

    def derivative_remained_on_preprocessor(self):

        future = self.check_preprocessor_client.call_async(CheckDerivativeRemained.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=1.0)
        if future.result() is not None:
            return future.result().derivative_remained
        else:
            raise RuntimeError(
                'Exception while calling service /simulation/openscenario_preprocessor/check: '
                + str(future.exception()))

    def print_debug(self, message: str):
        self.get_logger().info(message)


def main(args=None):

    rclpy.init(args=args)

    parser = ArgumentParser()

    parser.add_argument("--output-directory", default=Path("/tmp"), type=Path)

    parser.add_argument("--override-parameters", default=None, type=str)

    parser.add_argument("--global-frame-rate", default=30, type=float)

    parser.add_argument("-x", "--global-real-time-factor", default=1.0, type=float)

    parser.add_argument("-t", "--global-timeout", default=180, type=float)

    parser.add_argument("-s", "--scenario", default="/dev/null", type=Path)

    parser.add_argument("--record", action="store_true")

    parser.add_argument("--record-option", default="")

    parser.add_argument("--record-storage-id", default="")

    parser.add_argument("--ros-args", nargs="*")  # XXX DIRTY HACK
    parser.add_argument("-r", nargs="*")  # XXX DIRTY HACK

    args = parser.parse_args()

    test_runner = ScenarioTestRunner(
        global_frame_rate=args.global_frame_rate,
        global_real_time_factor=args.global_real_time_factor,
        global_timeout=args.global_timeout,
        output_directory=args.output_directory / "scenario_test_runner",
        override_parameters=args.override_parameters,
        record=args.record,
        record_option=args.record_option,
        record_storage_id=args.record_storage_id,
    )

    if args.scenario != Path("/dev/null"):
        try:
            test_runner.run_scenario(
                Scenario(
                    substitute_ros_package(args.scenario).resolve(),
                    args.global_frame_rate,
                )
            )
        except Exception as e:
            test_runner.get_logger().error(str(e))
            exit(1)
    else:
        print("No scenario is specified. Specify one.")


if __name__ == "__main__":
    """Entrypoint."""
    main()
