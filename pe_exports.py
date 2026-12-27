"""Read-only Windows PE (DLL/EXE) inspection using only the standard library.

Used to discover what functions USBC.dll exports WITHOUT loading or
calling the DLL. Loading/calling happens later, only in the 32-bit
bridge, after the exports are verified.
"""
from __future__ import annotations

import struct
from pathlib import Path

MACHINE_NAMES = {
    0x014C: "x86 (32-bit)",
    0x8664: "x64 (64-bit)",
    0x01C0: "ARM",
    0xAA64: "ARM64",
}


def _rva_to_offset(rva: int, sections: list[tuple[int, int, int, int]]) -> int | None:
    for virtual_size, virtual_address, raw_size, raw_ptr in sections:
        size = max(virtual_size, raw_size)
        if virtual_address <= rva < virtual_address + size:
            return raw_ptr + (rva - virtual_address)
    return None


def inspect_pe(path: str | Path) -> dict:
    """Return machine type and exported function names of a DLL/EXE."""
    data = Path(path).read_bytes()
    result: dict = {"path": str(path), "size_bytes": len(data), "exports": [], "error": None}
    try:
        if data[:2] != b"MZ":
            result["error"] = "not_a_pe_file"
            return result
        pe_offset = struct.unpack_from("<I", data, 0x3C)[0]
        if data[pe_offset:pe_offset + 4] != b"PE\x00\x00":
            result["error"] = "pe_signature_missing"
            return result
        machine, num_sections = struct.unpack_from("<HH", data, pe_offset + 4)
        result["machine"] = MACHINE_NAMES.get(machine, hex(machine))
        result["is_32bit"] = machine == 0x014C
        optional_size = struct.unpack_from("<H", data, pe_offset + 20)[0]
        optional_offset = pe_offset + 24
        magic = struct.unpack_from("<H", data, optional_offset)[0]
        # Data directories start at +96 (PE32) or +112 (PE32+).
        directories_offset = optional_offset + (96 if magic == 0x10B else 112)
        export_rva, export_size = struct.unpack_from("<II", data, directories_offset)

        sections = []
        section_offset = optional_offset + optional_size
        for i in range(num_sections):
            off = section_offset + i * 40
            virtual_size, virtual_address, raw_size, raw_ptr = struct.unpack_from("<IIII", data, off + 8)
            sections.append((virtual_size, virtual_address, raw_size, raw_ptr))

        if not export_rva:
            result["error"] = "no_export_table"
            return result
        export_offset = _rva_to_offset(export_rva, sections)
        if export_offset is None:
            result["error"] = "export_table_not_mapped"
            return result
        # IMAGE_EXPORT_DIRECTORY: Name RVA at +12, NumberOfNames at +24,
        # AddressOfNames RVA at +32.
        dll_name_rva = struct.unpack_from("<I", data, export_offset + 12)[0]
        num_names = struct.unpack_from("<I", data, export_offset + 24)[0]
        names_rva = struct.unpack_from("<I", data, export_offset + 32)[0]
        name_offset = _rva_to_offset(dll_name_rva, sections)
        if name_offset is not None:
            end = data.index(b"\x00", name_offset)
            result["dll_internal_name"] = data[name_offset:end].decode("ascii", "replace")
        names_offset = _rva_to_offset(names_rva, sections)
        if names_offset is None:
            result["error"] = "export_names_not_mapped"
            return result
        exports = []
        for i in range(min(num_names, 5000)):
            name_rva = struct.unpack_from("<I", data, names_offset + i * 4)[0]
            off = _rva_to_offset(name_rva, sections)
            if off is None:
                continue
            end = data.index(b"\x00", off)
            exports.append(data[off:end].decode("ascii", "replace"))
        result["exports"] = exports
        result["export_count"] = len(exports)
        return result
    except Exception as exc:  # diagnostic tool must never crash hard
        result["error"] = f"{type(exc).__name__}: {exc}"
        return result
