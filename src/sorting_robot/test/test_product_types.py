# Copyright 2024, All rights reserved.
#
# Licensed under the Apache License, Version 2.0

"""Unit tests for product_types module."""

import pytest

from sorting_robot.simulation.product_types import (
    DEFAULT_PRODUCT_TYPES,
    ClassificationRule,
    ProductTypeInfo,
    ProductTypeRegistry,
)


class TestProductTypeInfo:
    """Tests for ProductTypeInfo dataclass."""

    def test_creation(self) -> None:
        """Test creating a ProductTypeInfo."""
        info = ProductTypeInfo(
            type_name='red_cube',
            color='red',
            shape='cube',
            default_size=0.03,
            target_bin='bin_a',
        )
        assert info.type_name == 'red_cube'
        assert info.color == 'red'
        assert info.target_bin == 'bin_a'


class TestProductTypeRegistry:
    """Tests for ProductTypeRegistry class."""

    def test_default_types_loaded(self) -> None:
        """Test that default product types are loaded."""
        registry = ProductTypeRegistry()
        assert len(registry.get_available_types()) > 0

    def test_get_known_type(self) -> None:
        """Test looking up a known product type."""
        registry = ProductTypeRegistry()
        info = registry.get_product_type('red_cube')
        assert info is not None
        assert info.color == 'red'
        assert info.shape == 'cube'

    def test_get_unknown_type(self) -> None:
        """Test looking up an unknown product type returns None."""
        registry = ProductTypeRegistry()
        assert registry.get_product_type('nonexistent') is None

    def test_classify_red_product(self) -> None:
        """Test that red products classify to bin_a."""
        registry = ProductTypeRegistry()
        bin_id, _, confidence = registry.classify('red', 'cube')
        assert bin_id == 'bin_a'
        assert confidence > 0.0

    def test_classify_cylinder(self) -> None:
        """Test that cylinders classify to bin_b."""
        registry = ProductTypeRegistry()
        bin_id, _, confidence = registry.classify('green', 'cylinder')
        assert bin_id == 'bin_b'
        assert confidence > 0.0

    def test_classify_unknown_defaults_to_bin_b(self) -> None:
        """Test that unknown combinations default to bin_b."""
        registry = ProductTypeRegistry()
        bin_id, name, confidence = registry.classify('purple', 'triangle')
        assert bin_id == 'bin_b'
        assert name == 'default_to_bin_b'
        assert confidence > 0.0

    def test_get_type_name(self) -> None:
        """Test type name generation."""
        registry = ProductTypeRegistry()
        assert registry.get_type_name('red', 'cube') == 'red_cube'

    def test_custom_registry(self) -> None:
        """Test registry with custom types and rules."""
        custom_types = {
            'custom_type': ProductTypeInfo(
                type_name='custom_type',
                color='purple',
                shape='triangle',
                default_size=0.05,
                target_bin='bin_c',
            ),
        }
        custom_rules = [
            ClassificationRule(
                rule_name='purple_to_c',
                color_match='purple',
                shape_match=None,
                target_bin='bin_c',
                confidence=0.99,
            ),
        ]
        registry = ProductTypeRegistry(custom_types, custom_rules)
        assert registry.get_product_type('custom_type') is not None
        bin_id, _, _ = registry.classify('purple', 'anything')
        assert bin_id == 'bin_c'
