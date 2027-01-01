#!/usr/bin/env python3
import os
from bisect import insort

from opendbc.car.common.basedir import BASEDIR
from opendbc.car.fw_query_definitions import ECU_NAME
from opendbc.car.fw_versions import VERSIONS


def format_brand_fw_versions(brand, extra_fw_versions: None | dict[str, dict[tuple, list[bytes]]] = None):
  extra_fw_versions = extra_fw_versions or {}

  fingerprints_file = os.path.join(BASEDIR, f"{brand}/fingerprints.py")
  with open(fingerprints_file) as f:
    content = f.read()

  output, end = "", 0
  for car, ecus in VERSIONS[brand].items():
    car_line = f"  CAR.{car.name}: {{\n"
    start = content.index(car_line, end) + len(car_line)
    output += content[end:start]
    for key, fw_versions in ecus.items():
      fw_versions = list(fw_versions)
      for fw_version in extra_fw_versions.get(car, {}).get(key, []):
        if fw_version not in fw_versions:
          insort(fw_versions, fw_version)

      ecu, addr, sub_addr = key
      output += f"    (Ecu.{ECU_NAME[ecu]}, {addr:#x}, {hex(sub_addr) if sub_addr else None}): [\n"
      output += "".join(f"      {fw_version},\n" for fw_version in fw_versions)
      output += "    ],\n"
    end = content.index("  },\n", start)

  with open(fingerprints_file, "w") as f:
    f.write(output + content[end:])


if __name__ == "__main__":
  for brand in VERSIONS:
    format_brand_fw_versions(brand)
