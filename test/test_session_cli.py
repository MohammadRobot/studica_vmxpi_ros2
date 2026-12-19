#!/usr/bin/env python3
# Copyright (c) 2026 studica_vmxpi_ros2 contributors
# SPDX-License-Identifier: Apache-2.0
"""Independent PC session contracts without hardware or services."""

import importlib.machinery
import importlib.util
import json
import os
import shlex
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
loader = importlib.machinery.SourceFileLoader("studica_cli", str(ROOT / "scripts/studica"))
spec = importlib.util.spec_from_loader(loader.name, loader)
CLI = importlib.util.module_from_spec(spec)
loader.exec_module(CLI)


class SessionTests(unittest.TestCase):

    def test_duplicate_domains_rejected(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary)
            dds = path / "dds.xml"
            dds.write_text("<CycloneDDS/>")
            config = path / "sessions.json"
            config.write_text(json.dumps({"schema_version": 1, "sessions": {
                "robot01": {"kind": "robot", "domain_id": 11, "dds_config": str(dds)},
                "sim": {"kind": "sim", "domain_id": 11, "dds_config": str(dds)}}}))
            with self.assertRaisesRegex(ValueError, "distinct"):
                CLI.load_sessions(config)

    def test_child_environments_isolate_two_robots_and_sim(self):
        with patch.dict(os.environ, {"ROS_DOMAIN_ID": "99", "CYCLONEDDS_URI": "bad"}):
            environments = [CLI.environment({"kind": kind, "domain_id": domain,
                                            "dds_config": "/tmp/fixture.xml"})
                            for kind, domain in (("robot", 11), ("robot", 12), ("sim", 80))]
            self.assertEqual([env["ROS_DOMAIN_ID"] for env in environments], ["11", "12", "80"])
            self.assertEqual(environments[2]["STUDICA_USE_SIM_TIME"], "true")
            self.assertEqual(environments[0]["STUDICA_USE_SIM_TIME"], "false")
            self.assertEqual(os.environ["ROS_DOMAIN_ID"], "99")

    def test_same_application_argv_in_both_targets(self):
        command = ["ros2", "run", "robot_course_examples", "sensor_reporter"]
        for kind in ("robot", "sim"):
            result = CLI.command_for({"kind": kind}, "run", command)
            self.assertEqual(result[:len(command)], command)
            self.assertIn("use_sim_time:=" + ("true" if kind == "sim" else "false"), result)

    def test_remote_hardware_launch_and_mode_override_rejected(self):
        with self.assertRaises(ValueError):
            CLI.command_for({"kind": "robot"}, "launch", [])
        with self.assertRaises(ValueError):
            CLI.command_for({"kind": "sim"}, "mapping", ["mode:=hardware"])

    def test_update_requires_https_and_a_version(self):
        with self.assertRaises(ValueError):
            CLI.api_plan({"api_url": "http://robot.local"}, "update", ["v1"])
        self.assertEqual(CLI.api_plan({"api_url": "https://robot.local"}, "update", ["1.0"]),
                         ("POST", "https://robot.local/api/v1/updates/activate", {"version": "1.0"}))

    def _config(self, directory, sessions):
        path = Path(directory)
        loopback = path / "sim.xml"
        loopback.write_text((ROOT / "bringup/config/network/cyclonedds_sim.xml").read_text())
        peer = path / "peer.xml"
        peer.write_text("<CycloneDDS><Domain><General><Interfaces>"
                        "<NetworkInterface address='192.0.2.10'/></Interfaces></General>"
                        "</Domain></CycloneDDS>")
        for session in sessions.values():
            session["dds_config"] = str(loopback if session.pop("loopback", False) else peer)
        config = path / "sessions.json"
        config.write_text(json.dumps({"schema_version": 1, "sessions": sessions}))
        return config

    def test_remote_sim_accepts_peer_profile_and_refuses_local_launch(self):
        with tempfile.TemporaryDirectory() as temporary:
            config = self._config(temporary, {
                "classsim": {"kind": "sim", "remote": True, "domain_id": 90},
                "robot03": {"kind": "robot", "domain_id": 3}})
            sessions = CLI.load_sessions(config)
            for operation in ("launch", "mapping", "navigation"):
                with self.assertRaisesRegex(ValueError, "another computer"):
                    CLI.command_for(sessions["classsim"], operation, [])
            env = CLI.environment(sessions["classsim"])
            self.assertEqual(env["STUDICA_USE_SIM_TIME"], "true")
            self.assertNotIn("GZ_PARTITION", env)

    def test_local_sim_still_requires_loopback(self):
        with tempfile.TemporaryDirectory() as temporary:
            config = self._config(temporary, {"lab": {"kind": "sim", "domain_id": 80}})
            with self.assertRaisesRegex(ValueError, "loopback"):
                CLI.load_sessions(config)

    def test_remote_flag_only_for_simulation(self):
        with tempfile.TemporaryDirectory() as temporary:
            config = self._config(temporary, {
                "robot03": {"kind": "robot", "remote": True, "domain_id": 3}})
            with self.assertRaisesRegex(ValueError, "only a sim"):
                CLI.load_sessions(config)

    def test_env_exports_switch_only_domain_and_dds(self):
        robot = CLI.shell_exports("robot03", {"kind": "robot", "domain_id": 3,
                                              "dds_config": "/tmp/peer.xml"})
        sim = CLI.shell_exports("lab", {"kind": "sim", "domain_id": 80,
                                        "dds_config": "/tmp/sim.xml"})
        self.assertIn("export ROS_DOMAIN_ID=3\n", robot)
        self.assertIn("export STUDICA_SESSION=robot03\n", robot)
        self.assertIn("unset GZ_PARTITION\n", robot)
        self.assertIn("export ROS_DOMAIN_ID=80\n", sim)
        self.assertIn("export GZ_PARTITION=studica_sim_80\n", sim)
        for text in (robot, sim):
            self.assertNotIn("cmd_vel", text)

    def test_env_quotes_paths_for_eval(self):
        text = CLI.shell_exports("r", {"kind": "robot", "domain_id": 4,
                                       "dds_config": "/tmp/a b;touch x.xml"})
        line = next(item for item in text.splitlines() if item.startswith("export CYCLONEDDS_URI="))
        uri = Path("/tmp/a b;touch x.xml").as_uri()
        self.assertEqual(shlex.split(line), ["export", "CYCLONEDDS_URI=" + uri])

    def test_example_sessions_are_distinct_and_include_remote_sim(self):
        data = json.loads((ROOT / "deployment/sessions.example.json").read_text())
        domains = [session["domain_id"] for session in data["sessions"].values()]
        self.assertEqual(len(domains), len(set(domains)))
        self.assertTrue(data["sessions"]["classsim"]["remote"])


if __name__ == "__main__":
    unittest.main()
