"""Decode detection bags by their recorded schema, preserving legacy evidence.

Historical Detection2DArray records have no producer/generation identity. They
remain that type; assigning them invented provenance would falsify the record.
These studies analyse one detector generation at a time, so a new-format bag
spanning a switch must be split rather than mixing different model populations.
"""
class RecordedDetections:
    def __init__(self, reader):
        self._types = {t.name: t.type for t in reader.get_all_topics_and_types()}
        self._classes = {}
        self._identities = {}

    def decode(self, topic, data):
        from rosidl_runtime_py.utilities import get_message
        from rclpy.serialization import deserialize_message
        typename = self._types[topic]
        if typename not in ('vision_msgs/msg/Detection2DArray',
                             'mongla_interfaces/msg/DetectionFrame'):
            raise ValueError(f'{topic}: unsupported recorded detection type {typename!r}')
        if topic not in self._classes:
            self._classes[topic] = get_message(typename)
        msg = deserialize_message(data, self._classes[topic])
        if typename == 'mongla_interfaces/msg/DetectionFrame':
            if not msg.observed:
                return None               # reset events contain no image evidence
            identity = (msg.producer_id, msg.generation, msg.model_identity)
            prior = self._identities.setdefault(topic, identity)
            if identity != prior:
                raise ValueError(f'{topic}: recording spans detector generations; '
                                 'analyse each generation separately')
        return msg
