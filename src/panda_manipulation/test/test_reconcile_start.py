import unittest

from panda_manipulation.reconcile_start import ControllerState, StartupRefused, start_controller


NAME = 'joint_state_broadcaster'
TYPE = 'joint_state_broadcaster/JointStateBroadcaster'


def state(value, kind=TYPE):
    return [ControllerState(NAME, kind, value)]


class StartupContract(unittest.TestCase):
    def attempt(self, states, *, load=True, configure=True, activate=True):
        self.calls = []
        states = iter(states)

        def read():
            self.calls.append('read')
            return next(states)

        def step(label, value):
            def call(name):
                self.assertEqual(name, NAME)
                self.calls.append(label)
                return value
            return call

        return start_controller(NAME, TYPE, read=read, load=step('load', load),
                                configure=step('configure', configure), activate=step('activate', activate))

    def test_normal_start_requires_all_authoritative_states(self):
        states = [[], state('unconfigured'), state('inactive'), state('active')]
        self.assertEqual(self.attempt(states), 'acknowledged')
        self.assertEqual(self.calls, ['read','load','read','configure','read','activate','read'])

    def test_applied_load_with_missing_reply_never_reloads(self):
        states = [[], state('unconfigured'), state('inactive'), state('active')]
        self.assertEqual(self.attempt(states, load=None), 'confirmed_unconfigured_after_missing_reply')
        self.assertEqual(self.calls.count('load'), 1)
        self.assertEqual(self.calls.count('activate'), 1)

    def test_missing_reply_without_proof_never_configures(self):
        for after in (None, [], state('unconfigured', 'wrong_type'), state('active'), state('unconfigured')*2):
            with self.subTest(after=after):
                with self.assertRaisesRegex(StartupRefused, 'post-load'):
                    self.attempt([[], after], load=None)
                self.assertEqual(self.calls, ['read','load','read'])

    def test_negative_load_reply_is_not_a_timeout(self):
        with self.assertRaisesRegex(StartupRefused, 'explicitly rejected'):
            self.attempt([[], state('unconfigured')], load=False)
        self.assertEqual(self.calls, ['read','load'])

    def test_initial_missing_or_present_state_disallows_load(self):
        for before in (None, state('unconfigured')):
            with self.subTest(before=before):
                with self.assertRaisesRegex(StartupRefused, 'initial'):
                    self.attempt([before])
                self.assertEqual(self.calls, ['read'])

    def test_configure_and_activate_fail_closed_without_resending(self):
        for flag, expected, phase in ((dict(configure=None), ['read','load','read','configure'], 'configure'),
                                      (dict(activate=None), ['read','load','read','configure','read','activate'], 'activate')):
            with self.subTest(phase=phase):
                with self.assertRaisesRegex(StartupRefused, phase+': no positive acknowledgment'):
                    self.attempt([[], state('unconfigured'), state('inactive')], **flag)
                self.assertEqual(self.calls, expected)

    def test_activation_ack_does_not_substitute_active_state(self):
        with self.assertRaisesRegex(StartupRefused, 'post-activate'):
            self.attempt([[], state('unconfigured'), state('inactive'), state('inactive')])
        self.assertEqual(self.calls.count('activate'), 1)

    def test_existing_row_with_missing_state_is_not_absence(self):
        with self.assertRaisesRegex(StartupRefused, 'initial: unknown controller state'):
            self.attempt([state(None)])
        self.assertEqual(self.calls, ['read'])


if __name__ == '__main__':
    unittest.main()
