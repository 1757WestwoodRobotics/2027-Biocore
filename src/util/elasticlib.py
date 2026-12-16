# Imported from https://github.com/Gold872/elastic_dashboard/blob/main/elasticlib/elasticlib.py
from dataclasses import dataclass
from enum import Enum
import json

from ntcore import NetworkTableInstance, PubSubOptions, StringPublisher


class NotificationLevel(Enum):
    INFO = "INFO"
    WARNING = "WARNING"
    ERROR = "ERROR"


@dataclass(slots=True)
class Notification:
    """Represents a notification with display properties for Elastic dashboard."""

    level: NotificationLevel = NotificationLevel.INFO
    title: str = ""
    description: str = ""
    display_time: int = 3000
    width: float = 350
    height: float = -1


_publishers: dict[str, StringPublisher] = {}


def _get_publisher(topic_name: str, send_all: bool = False) -> StringPublisher:
    if topic_name not in _publishers:
        topic = NetworkTableInstance.get_default().get_string_topic(topic_name)
        _publishers[topic_name] = topic.publish(
            PubSubOptions(send_all=send_all, keep_duplicates=True)
        )
    return _publishers[topic_name]


def send_notification(notification: Notification) -> None:
    """Send a notification JSON payload to the Elastic dashboard."""
    publisher = _get_publisher("/Elastic/RobotNotifications", send_all=True)
    try:
        publisher.set(
            json.dumps(
                {
                    "level": notification.level.value,
                    "title": notification.title,
                    "description": notification.description,
                    "displayTime": notification.display_time,
                    "width": notification.width,
                    "height": notification.height,
                }
            )
        )
    except (TypeError, ValueError) as exc:
        print(f"Error serializing notification: {exc}")


def select_tab(tab_name: str) -> None:
    """Select the Elastic dashboard tab by name."""
    _get_publisher("/Elastic/SelectedTab").set(tab_name)


def select_tab_index(tab_index: int) -> None:
    """Select the Elastic dashboard tab by zero-based index."""
    select_tab(str(tab_index))
