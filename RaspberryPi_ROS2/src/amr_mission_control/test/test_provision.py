"""Remote.run of amr_mission_control/provision.py with a fake SSH session. No paramiko needed."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import provision  # noqa: E402


class _Channel:
    def __init__(self, sent, nopasswd):
        self.sent, self.nopasswd, self.cmd, self.stdin = sent, nopasswd, "", b""

    def set_combine_stderr(self, on):
        pass

    def exec_command(self, cmd):
        self.cmd = cmd
        self.sent.append(self)

    def sendall(self, data):
        self.stdin += data

    def shutdown_write(self):
        pass

    def recv_ready(self):
        return False

    def exit_status_ready(self):
        return True

    def recv_exit_status(self):
        return 1 if self.cmd == "sudo -n true" and not self.nopasswd else 0


@pytest.mark.parametrize("nopasswd,stdin", [(True, b"unit text"), (False, b"secret\nunit text")])
def test_password_is_sent_only_when_sudo_asks(nopasswd, stdin):
    sent = []

    class Ssh:
        def get_transport(self):
            return self

        def open_session(self):
            return _Channel(sent, nopasswd)

    r = provision.Remote.__new__(provision.Remote)
    r.ssh, r.password = Ssh(), "secret"
    assert r.run("cat > f", sudo=True, stdin="unit text")[0] == 0
    assert sent[-1].stdin == stdin
    assert sent[-1].cmd.startswith("sudo -n " if nopasswd else "sudo -S ")
