# Copyright 2024, All rights reserved.
#
# Licensed under the Apache License, Version 2.0

"""Rule-based product classification node.

Provides a service to classify products by color and shape into
sorting bins using configurable rules.
"""

import rclpy
from rclpy.node import Node

from sorting_robot_msgs.srv import ClassifyProduct
from sorting_robot.simulation.product_types import ProductTypeRegistry


class ClassifyProductNode(Node):
    """Node providing rule-based product classification service."""

    def __init__(self, **kwargs) -> None:
        """Initialize the classify product node."""
        super().__init__('classify_product_node', **kwargs)

        self._registry = ProductTypeRegistry()

        # Service
        self._classify_srv = self.create_service(
            ClassifyProduct,
            '/sorting_robot_control/classify_product',
            self._classify_callback,
        )

        self.get_logger().info('Classify product node started')

    def _classify_callback(
        self,
        request: ClassifyProduct.Request,
        response: ClassifyProduct.Response,
    ) -> ClassifyProduct.Response:
        """Handle ClassifyProduct service request.

        Args:
            request: Service request containing a Product message.
            response: Service response.

        Returns:
            Populated response with classification result.
        """
        product = request.product
        bin_id, classification, confidence = self._registry.classify(
            product.color, product.shape,
        )

        response.success = True
        response.message = f'Classified {product.type} as {classification}'
        response.assigned_bin = bin_id
        response.classification = classification
        response.confidence = confidence

        self.get_logger().info(
            f'Classified product {product.id} ({product.color} {product.shape})'
            f' -> {bin_id} ({classification}, conf={confidence:.2f})'
        )
        return response


def main(args: list = None) -> None:
    """Run the classify product node."""
    rclpy.init(args=args)
    node = ClassifyProductNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
