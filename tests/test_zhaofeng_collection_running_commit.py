# -*- coding: utf-8 -*-
'''兆丰适配层 ensure_running_commit 的单元测试（标准库 unittest，pytest 也能收集）。

按文件路径加载适配层；rospy 的 get_param / set_param / wait_for_message 用替身顶替，不连 master。
默认检验仓库里的适配层；环境变量 LETOOLS_ROOT、ADAPTER_PATH 仅用于改测别处的副本。
'''

import importlib.util
import os
import sys
import unittest
import tempfile
from contextlib import ExitStack
from unittest.mock import patch
from pathlib import Path

REPO_ROOT = Path(os.environ.get('LETOOLS_ROOT') or Path(__file__).resolve().parents[1])
ADAPTER_PATH = Path(os.environ.get('ADAPTER_PATH') or (
    REPO_ROOT / 'orchestration/nodes/zhaofeng_internal/kuavobrain_zhaofeng_collection_adapter.py'))
PARAM = '/kuavo/running_commit'
GOOD = 'd824a7b877b41d0b9e6a9ffe947e050d89ea9681'

if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

import rospy  # noqa: E402

from orchestration.nodes.kuavobrain_internal import kuavobrain_collection_client as collection

spec = importlib.util.spec_from_file_location('zhaofeng_adapter_under_test', ADAPTER_PATH)
adapter = importlib.util.module_from_spec(spec)
spec.loader.exec_module(adapter)


class EnsureRunningCommitTest(unittest.TestCase):
    def setUp(self):
        self.params = {}
        self.topic = None
        self.sets = []
        self.waits = []
        self.drop_writes = False
        saved = (rospy.get_param, rospy.set_param, rospy.wait_for_message)
        self.addCleanup(lambda: setattr(rospy, 'get_param', saved[0]))
        self.addCleanup(lambda: setattr(rospy, 'set_param', saved[1]))
        self.addCleanup(lambda: setattr(rospy, 'wait_for_message', saved[2]))

        def get_param(name, default=None):
            return self.params.get(name, default)

        def set_param(name, value):
            self.sets.append((name, value))
            if not self.drop_writes:
                self.params[name] = value

        def wait_for_message(topic, msg_type, timeout=None):
            self.waits.append((topic, timeout))
            if isinstance(self.topic, Exception):
                raise self.topic
            return msg_type(data=self.topic)

        rospy.get_param = get_param
        rospy.set_param = set_param
        rospy.wait_for_message = wait_for_message

    def test_existing_value_is_kept(self):
        self.params[PARAM] = 'already-there'
        self.topic = GOOD
        self.assertTrue(adapter.ensure_running_commit())
        self.assertEqual(self.params[PARAM], 'already-there')
        self.assertEqual((self.sets, self.waits), ([], []))

    def test_missing_or_blank_value_is_filled_from_topic(self):
        for stored in (None, '', '   ', 123):
            with self.subTest(stored=stored):
                self.params.clear()
                self.sets.clear()
                self.waits.clear()
                if stored is not None:
                    self.params[PARAM] = stored
                self.topic = GOOD
                self.assertTrue(adapter.ensure_running_commit(timeout=3.0))
                self.assertEqual(self.params[PARAM], GOOD)
                self.assertEqual(self.waits, [(PARAM, 3.0)])

    def test_invalid_topic_value_is_not_written(self):
        for bad in ('', 'abc', GOOD.upper(), GOOD + '0', 'g' * 40):
            with self.subTest(bad=bad):
                self.params.clear()
                self.sets.clear()
                self.topic = bad
                self.assertFalse(adapter.ensure_running_commit())
                self.assertEqual(self.sets, [])
                self.assertNotIn(PARAM, self.params)

    def test_topic_timeout_returns_false_without_writing(self):
        self.topic = rospy.ROSException('timeout')
        self.assertFalse(adapter.ensure_running_commit())
        self.assertEqual(self.sets, [])
        self.assertNotIn(PARAM, self.params)

    def test_readback_mismatch_returns_false(self):
        self.topic = GOOD
        self.drop_writes = True
        self.assertFalse(adapter.ensure_running_commit())
        self.assertEqual(self.sets, [(PARAM, GOOD)])

    def test_second_call_does_not_rewrite(self):
        self.topic = GOOD
        self.assertTrue(adapter.ensure_running_commit())
        self.assertTrue(adapter.ensure_running_commit())
        self.assertEqual((len(self.sets), len(self.waits)), (1, 1))


class CollectionSwitchTest(unittest.TestCase):
    def check_inactive(self, rename):
        with ExitStack() as stack:
            root = Path(stack.enter_context(tempfile.TemporaryDirectory()))
            path = root / 'kuavobrain_collection.yaml'
            path.write_text('auto_collection: {enabled: false}\nauto_label: {enabled: true}\n')
            if rename:
                path.rename(path.with_suffix('.bak'))
            client = adapter.ZhaofengCollectionClient(config_path=path)
            stack.callback(client.close)
            stack.enter_context(patch.dict(os.environ, STUDIO_DRY_RUN='0'))
            stack.enter_context(patch.object(adapter, '_collection_client', client))
            commit = stack.enter_context(patch.object(adapter, 'ensure_running_commit'))
            load = stack.enter_context(patch.object(adapter, 'load_collection_config',
                                                    wraps=adapter.load_collection_config))
            project_log = stack.enter_context(patch.object(adapter, 'LOGGER'))
            client_log = stack.enter_context(patch.object(collection, 'LOGGER'))
            adapter.preconnect_worker_collection()
            self.assertFalse(adapter.prepare_collection())
            self.assertFalse(client.request_prepare(event_callback=self.fail))
            for action in ('prepare', 'save', 'start', 'require_started', 'cancel_empty_batch', 'finish'):
                node = adapter.KuavobrainZhaofengCollectionAdapter(action, action, '/', {'action': action})
                if action == 'start':
                    node.global_blackboard.set(adapter.LABEL_TICKET_KEY, 'old ticket')
                self.assertIs(node.update(), adapter.Status.SUCCESS)
                if action == 'start':
                    self.assertIsNone(node.global_blackboard.get(adapter.LABEL_TICKET_KEY))
            for _ in range(20):
                self.assertTrue(client.request_stop())
                self.assertEqual(client.request_start_with_label(), (False, None))
                self.assertTrue(client.require_recording_started())
                self.assertTrue(client.request_cancel())
            adapter.finish_worker_collection()
            self.assertTrue(client.shutdown(timeout=0))
            load.assert_called_once_with(path)
            commit.assert_not_called()
            self.assertIsNone(client._worker)
            self.assertIsNone(client._event_thread)
            self.assertIsNone(client._label_worker)
            self.assertFalse(client._stop_pending)
            self.assertEqual(project_log.mock_calls, [])
            self.assertEqual(client_log.mock_calls, [])

    def test_renamed_config_skips_collection(self):
        self.check_inactive(rename=True)

    def test_disabled_collection_skips_collection(self):
        self.check_inactive(rename=False)

    def test_enabled_prepare_passes_validated_config_to_connection(self):
        with ExitStack() as stack:
            path = Path(stack.enter_context(tempfile.TemporaryDirectory())) / 'kuavobrain_collection.yaml'
            path.write_text('auto_collection: {enabled: true}\nplatform: {}\nrobot: {}\ntask: {id: "123"}\n')
            client = adapter.ZhaofengCollectionClient(config_path=path)
            stack.callback(client.close)
            stack.enter_context(patch.dict(os.environ, STUDIO_DRY_RUN='0'))
            connect = stack.enter_context(patch.object(client._connection, 'prepare', return_value={}))
            reload_config = stack.enter_context(patch.object(collection, 'load_collection_config',
                                                             side_effect=AssertionError('unexpected second read')))
            self.assertTrue(client.request_prepare())
            client._jobs.join()
            self.assertTrue(client._ready)
            connect.assert_called_once_with(client._config, client._rpc)
            self.assertEqual(client._config['task']['id'], '123')
            reload_config.assert_not_called()
            self.assertTrue(client.shutdown(timeout=2))


if __name__ == '__main__':
    unittest.main(verbosity=2)
