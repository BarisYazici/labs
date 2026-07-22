"""Byte-preserving H.264 Annex-B access-unit splitter.

A processed bag stores each camera's *entire* encoded H.264 stream as ONE
``foxglove.CompressedVideo`` message (see ``mcap_episode_reader``). Downstream a
Rerun ``VideoStream`` needs one sample *per frame*, so we must split that single
Annex-B blob back into its per-frame access units -- byte-for-byte, since this is
a raw extraction layer, not a transcoder.

Why not PyAV's ``av.CodecContext.create('h264','r').parse(blob)``? It was tried
first and rejected: on a real recorded blob it dropped one frame (543 vs 544) and
reformatted the bytes (concatenation no longer reproduced the input, off by ~566
bytes). PyAV's bitstream *parser* normalises start codes / buffers the tail frame;
it does not preserve bytes. So we split manually on NAL start-code boundaries,
which is byte-exact by construction (we only ever slice, never rewrite).

Frame (access-unit) boundary rule (a pragmatic subset of ITU-T H.264 7.4.1.2.4,
sufficient for the well-formed x264/ZED streams this deployment records, verified
against real bags -- each frame there is 5 slices, correctly regrouped):

* A VCL NAL (nal_unit_type 1..5) with ``first_mb_in_slice == 0`` starts a new
  primary coded picture *iff* the current access unit already holds a VCL NAL
  (the picture's later slices carry ``first_mb_in_slice != 0`` and stay attached).
  ``first_mb_in_slice`` is the first ``ue(v)`` of the slice header, and ue(v)==0
  is the single bit ``1`` -- so "first_mb == 0" is just: MSB of the first RBSP byte
  (the byte after the 1-byte NAL header) is set. No full Exp-Golomb decode needed.
* A non-VCL NAL (SPS=7, PPS=8, SEI=6, AUD=9, ...) that appears *after* a picture's
  slices belongs to the *next* access unit, so it also opens a new one.

Keyframe detection: an access unit is a keyframe iff it contains an IDR slice
(nal_unit_type == 5). Documented and chosen over PyAV's ``packet.is_keyframe``
because we are not demuxing through PyAV (see above).
"""

# nal_unit_type values (ITU-T H.264 Table 7-1) we key off of.
_NAL_TYPE_IDR = 5  # Coded slice of an IDR picture -> keyframe.
_VCL_NAL_TYPE_MIN = 1  # nal_unit_type 1..5 are VCL (Video Coding Layer) slices.
_VCL_NAL_TYPE_MAX = 5


def _iter_nal_units(blob: bytes) -> list[tuple[int, int, int]]:
    """Locate every NAL unit in an Annex-B ``blob``.

    Returns ``(start_code_offset, nal_header_offset, nal_unit_type)`` per NAL, in
    stream order. ``start_code_offset`` includes the full run of leading zero bytes
    of the start-code prefix (``00 00 01`` or ``00 00 00 01`` or longer), so that
    slicing the blob at these offsets is contiguous and byte-exact.
    """
    nals: list[tuple[int, int, int]] = []
    n = len(blob)
    i = 0
    while i + 3 <= n:
        if blob[i] == 0 and blob[i + 1] == 0 and blob[i + 2] == 1:
            start_code_offset = i
            # Back up over any extra leading zeros so the whole start-code prefix
            # (and only zeros) is attributed to this NAL's slice.
            while start_code_offset > 0 and blob[start_code_offset - 1] == 0:
                start_code_offset -= 1
            nal_header_offset = i + 3
            nal_unit_type = blob[nal_header_offset] & 0x1F
            nals.append((start_code_offset, nal_header_offset, nal_unit_type))
            i += 3
        else:
            i += 1
    return nals


def split_annexb_access_units(blob: bytes) -> list[tuple[bytes, bool]]:
    """Split an H.264 Annex-B ``blob`` into per-frame access units.

    Args:
        blob: The entire encoded Annex-B elementary stream for one camera.

    Returns:
        One ``(packet_bytes, is_keyframe)`` per access unit (frame), in stream
        order. ``b"".join(pkt for pkt, _ in result) == blob`` holds exactly
        (byte-for-byte preservation). ``is_keyframe`` is True iff the access unit
        contains an IDR slice.

    Returns ``[]`` for an empty blob or one containing no NAL start codes.
    """
    nals = _iter_nal_units(blob)
    if not nals:
        return []

    au_offsets: list[int] = []
    au_is_keyframe: list[bool] = []
    seen_vcl_in_au = False

    for start_code_offset, nal_header_offset, nal_unit_type in nals:
        is_vcl = _VCL_NAL_TYPE_MIN <= nal_unit_type <= _VCL_NAL_TYPE_MAX

        starts_new_au = False
        if not au_offsets:
            starts_new_au = True
        elif is_vcl:
            first_mb_is_zero = (blob[nal_header_offset + 1] & 0x80) != 0
            if first_mb_is_zero and seen_vcl_in_au:
                starts_new_au = True
        elif seen_vcl_in_au:
            # Non-VCL NAL after a completed picture -> belongs to the next AU.
            starts_new_au = True

        if starts_new_au:
            au_offsets.append(start_code_offset)
            au_is_keyframe.append(False)
            seen_vcl_in_au = False

        if nal_unit_type == _NAL_TYPE_IDR:
            au_is_keyframe[-1] = True
        if is_vcl:
            seen_vcl_in_au = True

    n = len(blob)
    packets: list[tuple[bytes, bool]] = []
    for index, offset in enumerate(au_offsets):
        end = au_offsets[index + 1] if index + 1 < len(au_offsets) else n
        packets.append((blob[offset:end], au_is_keyframe[index]))
    return packets
