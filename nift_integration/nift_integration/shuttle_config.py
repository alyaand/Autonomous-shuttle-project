#!/usr/bin/env python3
"""
File: shuttle_config.py
Author: Kane Weng
Date: Apr 2, 2026

Description:
  A centralized configuration module that defines the static physical, geometric, 
  and kinematic properties of the NiFT shuttle. By utilizing a frozen dataclass, 
  this module acts as a strict "single source of truth" for the vehicle's parameters, 
  ensuring that critical constants cannot be accidentally modified during runtime 
  by other nodes.

  Key Features:
  - Immutable State: The `@dataclass(frozen=True)` decorator makes all instantiated 
    parameters read-only, providing execution safety across the software stack.
  - Comprehensive Grouping: Keeps geometric parameters (dimensions, wheelbase) and 
    dynamic limits (max acceleration, steering limits) tightly coupled and easy to reference.
  - Zero-Overhead Integration: Easily imported by planners, controllers, and simulators 
    that require exact physical measurements to calculate vehicle kinematics.

Usage:
  from nift_integration.shuttle_config import ShuttleConfig
  
  config = ShuttleConfig()
  print(f"Vehicle Wheelbase: {config.wheel_base} m")
  print(f"Max Steering Angle: {config.max_steering_angle} rad")
"""
from dataclasses import dataclass

@dataclass(frozen=True)  # frozen=True makes the values read-only
class ShuttleConfig:
    """Static parameters for the NiFT shuttle."""
    
    # Geometric Parameters [m]
    wheel_radius: float = 0.228
    wheel_width: float = 0.213
    wheel_base: float = 2.082
    wheel_tread: float = 0.73533
    front_overhang: float = 0.4830572
    rear_overhang: float = 0.48977042
    height: float = 1.905
    length: float = 3.055
    width: float = 1.588
    
    # Kinematic and Dynamic Parameters
    max_steering_angle: float = 0.2618    # [rad] (~15°)
    max_speed: float = 4.91744            # [m/s]
    max_accel: float = 0.8                # [m/s²]
    max_decel: float = 7.0                # [m/s²]
    mass: float = 500.0                   # [kg]
    cog_height: float = 0.658             # [m]