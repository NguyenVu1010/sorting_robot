# Copyright 2024, All rights reserved.
#
# Licensed under the Apache License, Version 2.0

"""Product type registry and classification rules."""

from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple


@dataclass
class ProductTypeInfo:
    """Information about a product type.

    Attributes:
        type_name: Full type name (e.g. 'red_cube').
        color: Color name.
        shape: Shape name.
        default_size: Default size in meters.
        target_bin: Assigned sorting bin ID.
    """

    type_name: str
    color: str
    shape: str
    default_size: float
    target_bin: str


# Default product type registry
DEFAULT_PRODUCT_TYPES: Dict[str, ProductTypeInfo] = {
    'red_cube': ProductTypeInfo(
        type_name='red_cube',
        color='red',
        shape='cube',
        default_size=0.03,
        target_bin='bin_a',
    ),
    'blue_cube': ProductTypeInfo(
        type_name='blue_cube',
        color='blue',
        shape='cube',
        default_size=0.03,
        target_bin='bin_a',
    ),
    'green_cylinder': ProductTypeInfo(
        type_name='green_cylinder',
        color='green',
        shape='cylinder',
        default_size=0.03,
        target_bin='bin_b',
    ),
    'yellow_cylinder': ProductTypeInfo(
        type_name='yellow_cylinder',
        color='yellow',
        shape='cylinder',
        default_size=0.03,
        target_bin='bin_b',
    ),
    'red_sphere': ProductTypeInfo(
        type_name='red_sphere',
        color='red',
        shape='sphere',
        default_size=0.025,
        target_bin='bin_a',
    ),
    'blue_sphere': ProductTypeInfo(
        type_name='blue_sphere',
        color='blue',
        shape='sphere',
        default_size=0.025,
        target_bin='bin_b',
    ),
}


@dataclass
class ClassificationRule:
    """A rule for classifying products into bins.

    Attributes:
        rule_name: Descriptive name for the rule.
        color_match: Color to match (None = any).
        shape_match: Shape to match (None = any).
        target_bin: Bin to assign if rule matches.
        confidence: Confidence score for this rule.
    """

    rule_name: str
    color_match: Optional[str]
    shape_match: Optional[str]
    target_bin: str
    confidence: float = 0.95


# Default classification rules (evaluated in order, first match wins)
DEFAULT_CLASSIFICATION_RULES: List[ClassificationRule] = [
    ClassificationRule(
        rule_name='red_to_bin_a',
        color_match='red',
        shape_match=None,
        target_bin='bin_a',
        confidence=0.95,
    ),
    ClassificationRule(
        rule_name='blue_cubes_to_bin_a',
        color_match='blue',
        shape_match='cube',
        target_bin='bin_a',
        confidence=0.90,
    ),
    ClassificationRule(
        rule_name='cylinders_to_bin_b',
        color_match=None,
        shape_match='cylinder',
        target_bin='bin_b',
        confidence=0.90,
    ),
    ClassificationRule(
        rule_name='default_to_bin_b',
        color_match=None,
        shape_match=None,
        target_bin='bin_b',
        confidence=0.70,
    ),
]


class ProductTypeRegistry:
    """Registry for managing product types and classification.

    Attributes:
        product_types: Dictionary of product type name to info.
        classification_rules: Ordered list of classification rules.
    """

    def __init__(
        self,
        product_types: Optional[Dict[str, ProductTypeInfo]] = None,
        classification_rules: Optional[List[ClassificationRule]] = None,
    ) -> None:
        """Initialize the registry.

        Args:
            product_types: Product type definitions. Uses defaults if None.
            classification_rules: Classification rules. Uses defaults if None.
        """
        self.product_types = product_types or dict(DEFAULT_PRODUCT_TYPES)
        self.classification_rules = (
            classification_rules or list(DEFAULT_CLASSIFICATION_RULES)
        )

    def get_product_type(self, type_name: str) -> Optional[ProductTypeInfo]:
        """Look up a product type by name.

        Args:
            type_name: Product type name.

        Returns:
            ProductTypeInfo if found, None otherwise.
        """
        return self.product_types.get(type_name)

    def classify(
        self, color: str, shape: str
    ) -> Tuple[str, str, float]:
        """Classify a product by color and shape.

        Args:
            color: Product color.
            shape: Product shape.

        Returns:
            Tuple of (target_bin, classification_name, confidence).
        """
        for rule in self.classification_rules:
            color_ok = rule.color_match is None or rule.color_match == color
            shape_ok = rule.shape_match is None or rule.shape_match == shape
            if color_ok and shape_ok:
                return rule.target_bin, rule.rule_name, rule.confidence

        return 'bin_b', 'unclassified', 0.5

    def get_type_name(self, color: str, shape: str) -> str:
        """Generate a product type name from color and shape.

        Args:
            color: Product color.
            shape: Product shape.

        Returns:
            Product type name string.
        """
        return f'{color}_{shape}'

    def get_available_types(self) -> List[str]:
        """Get list of all registered product type names.

        Returns:
            List of product type name strings.
        """
        return list(self.product_types.keys())
