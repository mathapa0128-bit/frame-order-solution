# Notes

## Approach
1. Decode each PNG (pngjs) and area-average it to a 24x24x3 grid. This suppresses
   compression/sensor noise and makes distances cheap.
2. Pairwise distance = RMS difference of those features. Adjacent frames of a video
   differ least, so ordering is a shortest Hamiltonian *path* problem.
3. Add a zero-cost dummy node to turn the open path into a cycle (TSP), then:
   - n <= 12: exact Held-Karp DP.
   - otherwise: nearest-neighbour tours from 30 starts, each refined with 2-opt and
     Or-opt (segments of 1-3, either direction); keep the cheapest. Cut at the dummy node.
4. Only filenames go to stdout.

## Trade-offs
- Pure Node + pngjs: small, offline, no GPU. No optical flow / feature matching, so
  fast motion is not modelled explicitly.
- Distance matrix is O(n^2 * 1728); fine for thousands of frames, memory is O(n^2).
- Heuristic TSP is not guaranteed optimal for large n.

## Where it struggles
- **Direction**: a path is symmetric, so it may come out reversed. I use a weak prior: the
  end whose first frame has lower mean luminance goes first (fade-ins). It fixes the digits
  example but is a guess; real videos may still come out backwards.
- Scene cuts: the path may jump across a cut and splice segments in the wrong order.
- Static or looping content (identical frames, fades, repeated motion): ties/ambiguity.
- Fast motion or camera shake: neighbours may look less similar than frames two steps away.
- Synthetic sets like examples/digits (unrelated frames) carry no continuity signal,
  so order there is essentially arbitrary beyond colour similarity.
- Tested only on examples/digits (via Docker and Node); accuracy on real video is unverified.

