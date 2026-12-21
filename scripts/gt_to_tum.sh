#!/bin/bash
# Usage: ./gt_to_tum.sh ground_truth.zip > gt.tum
unzip -p "$1" ground_truth/registered_poses.csv |
  awk -F, '!/^#/ {printf "%d.%09d %s %s %s %s %s %s %s\n",$1,$2,$3,$4,$5,$6,$7,$8,$9}'
