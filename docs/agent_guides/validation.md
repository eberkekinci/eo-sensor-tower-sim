# Agent guide: release validation

1. Verify `.local/runtime.json` with `scripts/configure.py --check` and build the
   native transport with `scripts/build.py`.
2. Run the smallest affected tests, then `python -m unittest discover -s tests`.
3. Load every committed world with a compatible simulator in fast mode and project
   pacing. Check console warnings and clean shutdown.
4. Measure produced/delivered cadence from simulation timestamps and sequences;
   inspect queue drops, high-water marks, consumer errors, pacing, and sender
   errors.
5. Use real UDP receivers for all three complete RTP streams and non-video
   datagrams. Exercise malformed input, valid control, STOP, timeout/decay, and
   mode barriers.
6. For a visible or geometric change, state the expected view/motion and a
   refuting observation, give exact GUI reproduction steps, and wait for a human
   reviewer's approval.
7. Validate from a clean clone using only documented commands and no user-set
   environment variables. Confirm ignored outputs and local paths are absent.
8. Before any remote operation, present the final tree, features, omissions,
   license, tests, examples, codecs, limitations, and exact command for approval.
