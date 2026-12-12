"""
Base test framework for MSR testing module.

Provides utilities for creating verification and performance tests with standardized
CSV output format.
"""

import os
import csv
import json
from datetime import datetime
from typing import List, Dict, Any, Optional
from dataclasses import dataclass
from enum import Enum


class TestResult(Enum):
    """Test result enumeration."""
    PASS = "PASS"
    FAIL = "FAIL"
    ERROR = "ERROR"


@dataclass
class VerificationTestCase:
    """Data class for a single verification test case."""
    test_number: int
    test_info: str
    result: TestResult
    result_info: str
    test_config: Optional[str] = None  # Optional configuration/actions for reproducibility


@dataclass
class PerformanceTestCase:
    """Data class for a single performance test case."""
    test_number: int
    test_info: str  # Description from JSON
    filename: str  # Scenario filename
    num_links: int
    num_links_original: int  # Number of links before scaling
    scale: float
    robot_type: str
    planner: str
    astar_weight: float
    heuristic: str
    runtime: float
    nodes_expanded: int
    nodes_per_second: float
    cost: float
    memory_usage: float
    goal_found: bool


class TestFramework:
    """Base class for test framework with CSV output utilities."""

    def __init__(self, test_name: str, test_type: str = "verification", output_dir: Optional[str] = None):
        """
        Initialize test framework.

        Args:
            test_name: Name of the test (e.g., "forward_kinematics")
            test_type: Type of test ("verification" or "performance")
            output_dir: Optional custom output directory. If None, creates timestamped folder.
        """
        self.test_name = test_name
        self.test_type = test_type
        self.timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")

        # Create output directory
        if output_dir:
            # Use provided output directory
            self.output_dir = output_dir
            os.makedirs(self.output_dir, exist_ok=True)
        else:
            # Create timestamped directory for standalone test runs
            workspace_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
            self.output_dir = os.path.join(
                workspace_dir,
                'tests',
                'test_results',
                f"{test_name}_{self.timestamp}"
            )
            os.makedirs(self.output_dir, exist_ok=True)

    def save_verification_results(
        self,
        test_cases: List[VerificationTestCase],
        filename: Optional[str] = None
    ):
        """
        Save verification test results to CSV file.

        Args:
            test_cases: List of verification test cases
            filename: Output CSV filename (default: "{test_name}_results.csv")
        """
        # Use test name in filename by default to avoid overwriting
        if filename is None:
            filename = f"{self.test_name}_results.csv"

        filepath = os.path.join(self.output_dir, filename)

        # Check if any test case has configuration data
        has_config = any(case.test_config is not None for case in test_cases)

        with open(filepath, 'w', newline='') as csvfile:
            writer = csv.writer(csvfile)

            # Write header
            header = [
                "Test Number",
                "Test Information",
                "Result",
                "Result Information"
            ]
            if has_config:
                header.append("Test Configuration")
            writer.writerow(header)

            # Write test cases
            for case in test_cases:
                row = [
                    case.test_number,
                    case.test_info,
                    case.result.value,
                    case.result_info
                ]
                if has_config:
                    row.append(case.test_config if case.test_config else "")
                writer.writerow(row)

            # Write summary
            passed = sum(1 for case in test_cases if case.result == TestResult.PASS)
            total = len(test_cases)
            writer.writerow([])  # Empty row
            summary_row = [
                "Summary",
                f"{passed}/{total} tests passed",
                f"{(passed/total*100):.1f}%" if total > 0 else "N/A",
                ""
            ]
            if has_config:
                summary_row.append("")
            writer.writerow(summary_row)

        print(f"Verification results saved to: {filepath}")
        return filepath

    def save_performance_results(
        self,
        test_cases: List[PerformanceTestCase],
        filename: Optional[str] = None
    ):
        """
        Save performance test results to CSV file.
        If the file already exists, appends to it instead of overwriting.

        Args:
            test_cases: List of performance test cases
            filename: Output CSV filename (default: "{test_name}_results.csv")
        """
        # Use test name in filename by default to avoid overwriting
        if filename is None:
            filename = f"{self.test_name}_results.csv"

        filepath = os.path.join(self.output_dir, filename)
        
        # Check if file exists to determine if we need to write header
        file_exists = os.path.exists(filepath)
        
        # Open in append mode if file exists, write mode otherwise
        mode = 'a' if file_exists else 'w'

        with open(filepath, mode, newline='') as csvfile:
            writer = csv.writer(csvfile)

            # Write header only if creating new file
            if not file_exists:
                writer.writerow([
                    "Test Number",
                    "Description",
                    "Filename",
                    "Number of Links (Original)",
                    "Number of Links (Scaled)",
                    "Scale",
                    "Robot Type",
                    "Planner",
                    "A* Weight",
                    "Heuristic",
                    "Total Runtime (s)",
                    "Nodes Expanded",
                    "Nodes Per Second",
                    "Solution Cost",
                    "Memory Usage (MB)",
                    "Goal Found"
                ])

            # Write test cases
            for case in test_cases:
                writer.writerow([
                    case.test_number,
                    case.test_info,
                    case.filename,
                    case.num_links_original,
                    case.num_links,
                    f"{case.scale:.2f}",
                    case.robot_type,
                    case.planner,
                    f"{case.astar_weight:.2f}",
                    case.heuristic,
                    f"{case.runtime:.4f}",
                    case.nodes_expanded,
                    f"{case.nodes_per_second:.0f}",
                    f"{case.cost:.4f}",
                    f"{case.memory_usage:.2f}",
                    "Yes" if case.goal_found else "No"
                ])

        print(f"Performance results saved to: {filepath}")
        return filepath

    def save_test_metadata(self, metadata: Dict[str, Any]):
        """
        Save test metadata to JSON file.

        Args:
            metadata: Dictionary of metadata to save
        """
        filepath = os.path.join(self.output_dir, "metadata.json")

        metadata_with_defaults = {
            "test_name": self.test_name,
            "test_type": self.test_type,
            "timestamp": self.timestamp,
            **metadata
        }

        with open(filepath, 'w') as f:
            json.dump(metadata_with_defaults, f, indent=2)

        return filepath


def create_verification_test_case(
    test_number: int,
    test_info: str,
    passed: bool,
    result_info: str,
    error: Optional[Exception] = None,
    test_config: Optional[str] = None
) -> VerificationTestCase:
    """
    Helper function to create a verification test case.

    Args:
        test_number: Test case number
        test_info: Description of the test
        passed: Whether the test passed
        result_info: Additional information about the result
        error: Optional exception if test errored
        test_config: Optional test configuration for reproducibility

    Returns:
        VerificationTestCase instance
    """
    if error is not None:
        result = TestResult.ERROR
        result_info = f"ERROR: {str(error)}"
    elif passed:
        result = TestResult.PASS
    else:
        result = TestResult.FAIL

    return VerificationTestCase(
        test_number=test_number,
        test_info=test_info,
        result=result,
        result_info=result_info,
        test_config=test_config
    )


def create_performance_test_case(
    test_number: int,
    test_info: str,
    filename: str,
    num_links: int,
    runtime: float,
    num_links_original: int = None,
    scale: float = 1.0,
    robot_type: str = "MSR_Kinematic_Model",
    planner: str = "Astar",
    astar_weight: float = 1.0,
    heuristic: str = "Euclidean",
    nodes_expanded: int = 0,
    cost: float = 0.0,
    memory_usage: float = 0.0,
    goal_found: bool = False
) -> PerformanceTestCase:
    """
    Helper function to create a performance test case.

    Args:
        test_number: Test case number
        test_info: Description of the test
        filename: Scenario filename
        num_links: Number of robot links (after scaling)
        runtime: Total runtime in seconds
        num_links_original: Number of robot links before scaling (defaults to num_links if not provided)
        scale: Geometric scale factor
        robot_type: Type of robot model (e.g., "MSR_Kinematic_Model")
        planner: Planner name (e.g., "Astar")
        astar_weight: A* weight parameter
        heuristic: Heuristic name (e.g., "Euclidean")
        nodes_expanded: Number of nodes expanded during search
        cost: Solution cost
        memory_usage: Memory usage in MB
        goal_found: Whether goal was found

    Returns:
        PerformanceTestCase instance
    """
    # Calculate nodes per second
    nodes_per_second = nodes_expanded / runtime if runtime > 0 else 0.0
    
    # Default num_links_original to num_links if not provided
    if num_links_original is None:
        num_links_original = num_links

    return PerformanceTestCase(
        test_number=test_number,
        test_info=test_info,
        filename=filename,
        num_links=num_links,
        num_links_original=num_links_original,
        scale=scale,
        robot_type=robot_type,
        planner=planner,
        astar_weight=astar_weight,
        heuristic=heuristic,
        runtime=runtime,
        nodes_expanded=nodes_expanded,
        nodes_per_second=nodes_per_second,
        cost=cost,
        memory_usage=memory_usage,
        goal_found=goal_found
    )
