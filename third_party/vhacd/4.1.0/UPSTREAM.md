# V-HACD 4.1.0

The BSD 3-Clause license is unchanged from
[upstream revision `22ec20a7f8ea221ab600df869369b9c6a258cb10`](https://github.com/kmammou/v-hacd/tree/22ec20a7f8ea221ab600df869369b9c6a258cb10).
The vendored header retains the upstream copyright and the Collide changes
from the desktop source tag. Those changes add an opt-in validated mesh
path which preserves input connectivity and return an empty hull for
degenerate initial construction candidates. The header remains under the
upstream BSD 3-Clause terms.

V-HACD is used by the optional collision geometry authoring adapter.
The standalone Clang viewer and smoke build do not compile V-HACD.
