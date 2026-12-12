"""bag の読み書き（rosbag2_py）と、replay に必要な bag の検査。"""
import os

import yaml


def bag_topics(bag_dir):
    """{topic: (type, message_count)}。metadata.yaml から読む（再生しない）。"""
    with open(os.path.join(bag_dir, 'metadata.yaml'), 'r') as f:
        info = yaml.safe_load(f)['rosbag2_bagfile_information']
    return {t['topic_metadata']['name']: (t['topic_metadata']['type'], t['message_count'])
            for t in info['topics_with_message_count']}


def missing_topics(bag_dir, required):
    present = bag_topics(bag_dir)
    return [t for t in required if t not in present]


def write_bag(path, topics, messages, storage_id='mcap'):
    """topics = {name: type}、messages = [(name, t_ns, msg)]。"""
    import rosbag2_py
    from rclpy.serialization import serialize_message
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=path, storage_id=storage_id),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    for i, (name, typ) in enumerate(topics.items()):
        try:   # Jazzy 以降は id が要る。Humble は無い
            meta = rosbag2_py.TopicMetadata(id=i, name=name, type=typ, serialization_format='cdr')
        except TypeError:
            meta = rosbag2_py.TopicMetadata(name=name, type=typ, serialization_format='cdr')
        w.create_topic(meta)
    for name, t_ns, msg in messages:
        w.write(name, serialize_message(msg), t_ns)
    del w


def read_messages(path, storage_id='mcap'):
    """[(topic, t_ns, msg)]（記録順）。"""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id=storage_id), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types()}
    out = []
    while r.has_next():
        name, data, t_ns = r.read_next()
        out.append((name, t_ns, deserialize_message(data, types[name])))
    return out
