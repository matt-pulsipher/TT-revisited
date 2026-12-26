"""Stage private instruction-test data. The tools only see raw RAM."""
from pathlib import Path
import shutil
import zipfile


def has_ram(directory, name):
    return any((Path(directory) / (name + suffix)).is_file() for suffix in (".ram", ".p2s"))


def ram_fixture(directory, name, scratch, *, iop=False):
    suffix, size = (".iop.ram", 2 << 20) if iop else (".ram", 32 << 20)
    source = Path(directory) / (name + suffix)
    dest = Path(scratch) / (name + suffix)
    if source.is_file():
        if source.stat().st_size != size:
            raise ValueError(f"Wrong fixture size for {source}")
        shutil.copyfile(source, dest)
    else:
        # Older test sets archived both processors together. Keep archive
        # handling here so no program or installed utility needs that format.
        with zipfile.ZipFile(Path(directory) / (name + ".p2s")) as archive:
            member = archive.getinfo("iopMemory.bin" if iop else "eeMemory.bin")
            if member.file_size != size:
                raise ValueError(f"Wrong fixture size for {member.filename}")
            dest.write_bytes(archive.read(member))
    return dest
