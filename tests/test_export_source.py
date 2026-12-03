"""RSExportProcess's `source/`: a copy of the open document, and never at the cost of a file. Run as in test_ik_commands."""

from test_ik_commands import STUBS, _run

EXPORT = STUBS + '''
import os, tempfile
from pathlib import Path
import rs_export_process as export

folder = Path(tempfile.mkdtemp()) / "plan"
source = folder / "source"

def open_document(path, writes=True):
    """The document open in Rhino; `Write3dmFile` writes what is open, not what is saved."""
    def write(target, options):
        assert options.UpdateDocumentPath is False
        if writes:
            Path(target).write_text("as open")
        return writes
    sc.doc.Path, sc.doc.Write3dmFile = str(path), write

def files():
    return {p.name: p.read_text() for p in source.iterdir() if p.suffix == ".3dm"}
'''


def test_source_gets_the_document_as_it_is_open_and_the_own_file_stays():
    _run(EXPORT, """
        own = folder.parent / "design.3dm"
        own.write_text("as saved")
        source.mkdir(parents=True)
        (source / "old_name.3dm").write_text("earlier export")
        open_document(own)
        assert export._write_sources(str(folder), ikf.config) == ""
        assert files() == {"design.3dm": "as open"} and own.read_text() == "as saved"
        assert (source / "joint_pairs.json").is_file() and (source / "robotic_tools.json").is_file()
        open_document("")  # never saved: named after the folder
        assert export._write_sources(str(folder), ikf.config) == "" and files() == {"plan.3dm": "as open"}
    """)


def test_a_copy_that_cannot_be_written_deletes_nothing_and_is_reported():
    _run(EXPORT, """
        source.mkdir(parents=True)
        (source / "design.3dm").write_text("earlier export")
        open_document(folder.parent / "design.3dm", writes=False)
        assert "NO COPY" in export._write_sources(str(folder), ikf.config)
        assert files() == {"design.3dm": "earlier export"}
    """)


def test_the_folder_the_open_document_is_in_is_refused():
    _run(EXPORT, """
        other = folder.parent / "other"
        open_document(source / "design.3dm")
        picks = iter([str(folder), str(other)])
        export.rs.BrowseForFolder = lambda **_options: next(picks)
        export._ask_existing = lambda *_args: "overwrite"
        source.mkdir(parents=True)
        assert export._pick_folder("RSExportProcess") == str(other)
        assert export.rs.MessageBox.call_count == 1
        open_document(folder / "design.3dm")  # beside source/: not touched by the export
        assert not export._holds_open_document(str(folder))
        open_document("")
        assert not export._holds_open_document(str(folder))
    """)
