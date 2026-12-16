from wpiutil import Alert

_ALERT_CACHE: dict[tuple[str, str], Alert] = {}


def get_or_create_alert(
    group: str, alert_id: str, text: str, level: Alert.Level
) -> Alert:
    """Return a cached `wpiutil.Alert` so repeated robot/container setup never reallocates."""
    key = (group, alert_id)
    if key not in _ALERT_CACHE:
        _ALERT_CACHE[key] = Alert(group, alert_id, text, level)
    return _ALERT_CACHE[key]
