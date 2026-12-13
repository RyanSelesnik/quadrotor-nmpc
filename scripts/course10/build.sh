#!/bin/bash
# Rebuilds ../../story-data.js: the two courses searched, planned and flown. Needs node, and python with casadi + numpy.
set -e
work=$(mktemp -d); cp "$(dirname "$0")"/*.{js,py} "$work"; cd "$work"
routes='const {run}=require("./rrt.js");const o={};for(const s of [1,2])o[s]=run(s).path;console.log(JSON.stringify(o))'
node -e "$routes" > route_thin.json; EXACT=1 node -e "$routes" > route_exact.json
B=.04 node -e "$routes" > route_thick.json; B=.04 node tree.js > tree_thick.json
node tree.js > tree_thin.json; EXACT=1 node tree.js > tree_exact.json
python3 c10.py real 1; python3 c10.py fixed 1; B=.04 python3 c10.py thick 1; python3 hover.py; python3 export.py "$OLDPWD"
