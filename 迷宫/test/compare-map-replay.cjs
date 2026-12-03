'use strict';
const fs=require('node:fs');
const path=require('node:path');
const {gunzipSync}=require('node:zlib');
const {MazeMap}=require('../maze-map.cjs');

// Inputs are a gzipped JSONL recording and an extracted copy of the old maze module.
const [recording,baseline]=process.argv.slice(2);
if(!recording||!baseline)throw Error('Usage: node compare-map-replay.cjs scans.jsonl.gz previous/maze-map.cjs');
const previous=new (require(path.resolve(baseline)).MazeMap)(),current=new MazeMap();
function evaluate(map,scan){
  if(!map.accept(scan))throw Error('Invalid or out-of-order scan at '+scan.stamp);
  const search=map.search(1000);
  let next;
  do{next=search.next();}while(!next.done);
  return {departureClear:map.footprintClear(...map.pose),goal:next.value,note:map.note};
}
for(const line of gunzipSync(fs.readFileSync(recording)).toString('utf8').trim().split(/\r?\n/)){
  const scan=JSON.parse(line);
  console.log(JSON.stringify({stamp:scan.stamp,pose:scan.pose,coverage:scan.coverage,
    previous:evaluate(previous,scan),current:evaluate(current,scan)}));
}
