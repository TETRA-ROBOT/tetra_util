"""person_follow.xml 의 BT 노드가 Jazzy Nav2 에 있는 이름인지 (오타면 bt_navigator 가 목표를 거부한다)."""
import os
import xml.etree.ElementTree as ElementTree

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
TREE = os.path.join(HERE, '..', 'behavior_trees', 'person_follow.xml')
NAV2_NODES = '/opt/ros/jazzy/share/nav2_behavior_tree/nav2_tree_nodes.xml'
BT_CPP_BUILTIN = {'root', 'BehaviorTree', 'Sequence', 'Fallback', 'ForceSuccess', 'KeepRunningUntilFailure',
                  'ReactiveSequence', 'Inverter'}


@pytest.mark.skipif(not os.path.isfile(NAV2_NODES), reason='Jazzy Nav2 가 없는 PC')
def test_all_nodes_exist_in_nav2():
    known = {element.get('ID') for element in ElementTree.parse(NAV2_NODES).getroot().iter() if element.get('ID')}
    used = {element.tag for element in ElementTree.parse(TREE).getroot().iter()}
    unknown = used - known - BT_CPP_BUILTIN
    assert not unknown, unknown


def test_no_truncate_and_no_recovery():
    tags = {element.tag for element in ElementTree.parse(TREE).getroot().iter()}
    assert 'TruncatePath' not in tags and 'Spin' not in tags and 'BackUp' not in tags
    assert 'GoalUpdater' in tags
