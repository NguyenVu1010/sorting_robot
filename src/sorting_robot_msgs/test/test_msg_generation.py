import pytest


def test_product_msg():
    """Test that the Product message can be instantiated and has expected fields."""
    from sorting_robot_msgs.msg import Product

    msg = Product()
    assert hasattr(msg, 'id')
    assert hasattr(msg, 'type')
    assert hasattr(msg, 'color')
    assert hasattr(msg, 'shape')
    assert hasattr(msg, 'pose')
    assert hasattr(msg, 'size')
    assert hasattr(msg, 'is_on_conveyor')
    assert hasattr(msg, 'is_picked')
    assert hasattr(msg, 'assigned_bin')


def test_product_array_msg():
    """Test that the ProductArray message can be instantiated and has expected fields."""
    from sorting_robot_msgs.msg import ProductArray

    msg = ProductArray()
    assert hasattr(msg, 'header')
    assert hasattr(msg, 'products')


def test_product_ready_msg():
    """Test that the ProductReady message can be instantiated and has expected fields."""
    from sorting_robot_msgs.msg import ProductReady

    msg = ProductReady()
    assert hasattr(msg, 'header')
    assert hasattr(msg, 'product')
    assert hasattr(msg, 'pick_pose')
    assert hasattr(msg, 'time_remaining')


def test_conveyor_state_msg():
    """Test that the ConveyorState message can be instantiated and has expected fields."""
    from sorting_robot_msgs.msg import ConveyorState

    msg = ConveyorState()
    assert hasattr(msg, 'header')
    assert hasattr(msg, 'speed')
    assert hasattr(msg, 'length')
    assert hasattr(msg, 'width')
    assert hasattr(msg, 'is_running')
    assert hasattr(msg, 'product_count')


def test_sorting_state_msg():
    """Test that the SortingState message can be instantiated and has expected fields."""
    from sorting_robot_msgs.msg import SortingState

    msg = SortingState()
    assert hasattr(msg, 'header')
    assert hasattr(msg, 'state')
    assert hasattr(msg, 'state_name')
    assert hasattr(msg, 'current_product_id')
    assert hasattr(msg, 'target_bin')
    assert hasattr(msg, 'cycle_time')
    assert hasattr(msg, 'total_sorted')
    assert hasattr(msg, 'total_failed')


def test_pick_place_status_msg():
    """Test that the PickPlaceStatus message can be instantiated and has expected fields."""
    from sorting_robot_msgs.msg import PickPlaceStatus

    msg = PickPlaceStatus()
    assert hasattr(msg, 'header')
    assert hasattr(msg, 'is_executing')
    assert hasattr(msg, 'phase')
    assert hasattr(msg, 'progress')
    assert hasattr(msg, 'product_id')


def test_sorting_bin_msg():
    """Test that the SortingBin message can be instantiated and has expected fields."""
    from sorting_robot_msgs.msg import SortingBin

    msg = SortingBin()
    assert hasattr(msg, 'bin_id')
    assert hasattr(msg, 'bin_type')
    assert hasattr(msg, 'pose')
    assert hasattr(msg, 'size')
    assert hasattr(msg, 'capacity')
    assert hasattr(msg, 'current_count')


def test_all_messages_importable():
    """Test that all message types can be imported."""
    from sorting_robot_msgs.msg import (
        Product,
        ProductArray,
        ProductReady,
        ConveyorState,
        SortingState,
        PickPlaceStatus,
        SortingBin,
    )


def test_all_services_importable():
    """Test that all service types can be imported."""
    from sorting_robot_msgs.srv import (
        GetProductInfo,
        RemoveProduct,
        SpawnProduct,
        SetConveyorSpeed,
        SetFrame,
        SetGripperPosition,
        ClassifyProduct,
        GetSortingBins,
    )


def test_all_actions_importable():
    """Test that all action types can be imported."""
    from sorting_robot_msgs.action import PickPlace, MoveToNamedPose


def test_sorting_state_constants():
    """Test that SortingState constants are defined correctly."""
    from sorting_robot_msgs.msg import SortingState

    assert SortingState.IDLE == 0
    assert SortingState.WAITING_FOR_PRODUCT == 1
    assert SortingState.CLASSIFYING == 2
    assert SortingState.PICKING == 3
    assert SortingState.PLACING == 4
    assert SortingState.RETURNING_HOME == 5
    assert SortingState.ERROR == 6


def test_product_default_values():
    """Test that Product message has sensible default values."""
    from sorting_robot_msgs.msg import Product

    msg = Product()
    assert msg.id == ''
    assert msg.type == ''
    assert msg.color == ''
    assert msg.shape == ''
    assert msg.size == 0.0
    assert msg.is_on_conveyor is False
    assert msg.is_picked is False
    assert msg.assigned_bin == ''


def test_conveyor_state_default_values():
    """Test that ConveyorState message has sensible default values."""
    from sorting_robot_msgs.msg import ConveyorState

    msg = ConveyorState()
    assert msg.speed == 0.0
    assert msg.length == 0.0
    assert msg.width == 0.0
    assert msg.is_running is False
    assert msg.product_count == 0


def test_pick_place_action_goal():
    """Test that PickPlace action goal can be instantiated."""
    from sorting_robot_msgs.action import PickPlace

    goal = PickPlace.Goal()
    assert hasattr(goal, 'product_id')
    assert hasattr(goal, 'pick_pose')
    assert hasattr(goal, 'place_pose')
    assert hasattr(goal, 'bin_id')


def test_pick_place_action_result():
    """Test that PickPlace action result can be instantiated."""
    from sorting_robot_msgs.action import PickPlace

    result = PickPlace.Result()
    assert hasattr(result, 'success')
    assert hasattr(result, 'message')
    assert hasattr(result, 'total_time')


def test_pick_place_action_feedback():
    """Test that PickPlace action feedback can be instantiated."""
    from sorting_robot_msgs.action import PickPlace

    feedback = PickPlace.Feedback()
    assert hasattr(feedback, 'phase')
    assert hasattr(feedback, 'progress')
    assert hasattr(feedback, 'status_message')


def test_move_to_named_pose_action_goal():
    """Test that MoveToNamedPose action goal can be instantiated."""
    from sorting_robot_msgs.action import MoveToNamedPose

    goal = MoveToNamedPose.Goal()
    assert hasattr(goal, 'pose_name')
    assert hasattr(goal, 'velocity_scaling')


def test_move_to_named_pose_action_result():
    """Test that MoveToNamedPose action result can be instantiated."""
    from sorting_robot_msgs.action import MoveToNamedPose

    result = MoveToNamedPose.Result()
    assert hasattr(result, 'success')
    assert hasattr(result, 'message')
    assert hasattr(result, 'total_time')


def test_move_to_named_pose_action_feedback():
    """Test that MoveToNamedPose action feedback can be instantiated."""
    from sorting_robot_msgs.action import MoveToNamedPose

    feedback = MoveToNamedPose.Feedback()
    assert hasattr(feedback, 'progress')
    assert hasattr(feedback, 'status_message')


def test_service_request_response_types():
    """Test that service request and response types can be instantiated."""
    from sorting_robot_msgs.srv import GetProductInfo

    req = GetProductInfo.Request()
    assert hasattr(req, 'product_id')

    resp = GetProductInfo.Response()
    assert hasattr(resp, 'success')
    assert hasattr(resp, 'message')
    assert hasattr(resp, 'product')


def test_classify_product_service():
    """Test that ClassifyProduct service types can be instantiated."""
    from sorting_robot_msgs.srv import ClassifyProduct

    req = ClassifyProduct.Request()
    assert hasattr(req, 'product')

    resp = ClassifyProduct.Response()
    assert hasattr(resp, 'success')
    assert hasattr(resp, 'message')
    assert hasattr(resp, 'assigned_bin')
    assert hasattr(resp, 'classification')
    assert hasattr(resp, 'confidence')


def test_get_sorting_bins_service():
    """Test that GetSortingBins service types can be instantiated."""
    from sorting_robot_msgs.srv import GetSortingBins

    req = GetSortingBins.Request()
    resp = GetSortingBins.Response()
    assert hasattr(resp, 'bins')
