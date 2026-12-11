# Lane-position trial and native-message regression

The original candidate introduced a runtime TypeError by slicing a capnp DynamicListReader. The December 11 correction replaces that slice with integer indexing without changing thresholds or control policy.

The archived failed implementation reproduces the exact error with a real cereal reader. The corrected implementation passes 4 native reader/builder tests and 14 lane/turn coordinator tests, plus 47 focused checks. These are not whole-controlsd or closed-loop vehicle validation.

The candidate keeps bounded integral feedback, the existing proportional/heading response and the existing clearance and steering limits. Faint-line assistance remains excluded.

Historical geometry comparison: 2,170 frames. Synthetic feedback: four cases. The supplied analysis harnesses expect current/ and candidate/ source captures reconstructed from the pre-trial backup and this branch. No private drive data is included.
