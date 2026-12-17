import unittest

from nightwatch_ui.alert import AlertDispatcher, build_payload


class TestBuildPayload(unittest.TestCase):

    def test_feishu_payload(self):
        p = build_payload(
            'https://open.feishu.cn/open-apis/bot/v2/hook/abc', 'hello')
        self.assertEqual(p['msg_type'], 'text')
        self.assertEqual(p['content']['text'], 'hello')

    def test_wecom_payload(self):
        p = build_payload(
            'https://qyapi.weixin.qq.com/cgi-bin/webhook/send?key=x', 'hi')
        self.assertEqual(p['msgtype'], 'text')
        self.assertEqual(p['text']['content'], 'hi')


class TestDispatcher(unittest.TestCase):

    def test_disabled_by_default(self):
        d = AlertDispatcher(webhook='')
        self.assertFalse(d.enabled())
        self.assertFalse(d.push('x'))

    def test_push_requires_text(self):
        d = AlertDispatcher(webhook='')
        self.assertFalse(d.push(''))

    def test_enabled_flag(self):
        d = AlertDispatcher(
            webhook='https://open.feishu.cn/open-apis/bot/v2/hook/x',
            auto_start=False)
        self.assertTrue(d.enabled())
        self.assertTrue(d.push('hello'))
        self.assertEqual(d._queue.qsize(), 1)


if __name__ == '__main__':
    unittest.main()
