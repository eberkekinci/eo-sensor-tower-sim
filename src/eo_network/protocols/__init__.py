"""Protocol implementations shipped with the project.

`eot1` is the default and is what the project's own tools, the reference
receiver and the intermediate tracker speak. `example_compact` exists for the
same reason the `pure_python` transport backend does: it is a second, genuinely
different implementation, so the seam is demonstrated rather than asserted.

Your own protocol does not belong here. Put it in your own package and name it
as `module:ClassName` in `config/network.yaml` — see `docs/how-to/custom-codecs.md`.
"""
