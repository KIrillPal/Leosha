from unittest.mock import patch

import pytest

from leo_client.session import reconnect


def test_reconnect_without_dns():
    with patch("leo_client.session.open_link", return_value="connected") as dial:
        assert reconnect("10.0.0.1", "", "", None, 2, 10) == "connected"
        dial.assert_called_once_with("10.0.0.1", "", None, search_budget_sec=2)


def test_fallback_then_retry_original_host():
    with patch("leo_client.session.open_link", side_effect=[TimeoutError, TimeoutError, "ok"]) as dial:
        args = ("10.0.0.1", "leo.example", "", None, 2, 10)
        with pytest.raises(TimeoutError):
            reconnect(*args)
        assert reconnect(*args) == "ok"
        assert [c.args[0] for c in dial.call_args_list] == ["10.0.0.1", "leo.example", "10.0.0.1"]
        assert dial.call_args_list[1].kwargs == dict(skip_ip="10.0.0.1", search_budget_sec=2)


def test_direct_host_never_uses_another_address():
    with patch("leo_client.session.open_link", side_effect=TimeoutError) as dial:
        with pytest.raises(TimeoutError):
            reconnect("10.0.0.1", "10.0.0.1", "", None, 2, 10)
        assert dial.call_count == 1
