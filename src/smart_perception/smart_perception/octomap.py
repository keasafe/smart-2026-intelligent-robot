#!/usr/bin/env python3
"""Compatibility entry point for the complete PointCloud2 OctoMap publisher."""

from smart_perception.table_octomap import TableOctomap, main


__all__ = ["TableOctomap", "main"]


if __name__ == "__main__":
    main()
