# MAVLink v2 C headers (only what Lattice sends)

Official generated headers, copied without changes. Do not edit them.

- Source: <https://github.com/mavlink/c_library_v2>
- Pinned commit: `17d42c31e8ca30a9e6dd85a8393953878f414bf3`
- Generated from `mavlink/mavlink` revision `99248c8be7ccf7e5f9cd74e57d487e8f0320a7da`
- Licence: `COPYING`, taken from that `mavlink/mavlink` revision, because the C
  library repository has no licence file. Generated code is MIT licensed.

Copied: the seven shared headers at the top level, the `minimal` dialect
(HEARTBEAT) and four single message headers: SYS_STATUS, ATTITUDE and STATUSTEXT
from `common`, GLOBAL_POSITION_INT from `standard`.

To add a message, copy its `mavlink_msg_<name>.h` from the same commit and
include it in `app/src/mavlink_out.c`. Enums from `common.h` are not here (it
pulls in every message), so the few values needed are written out there.
