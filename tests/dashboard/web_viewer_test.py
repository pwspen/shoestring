import base64
import hashlib
import io
import tarfile
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import rerun

from robot.dashboard import web_viewer


def package(files: dict[str, bytes]) -> bytes:
    """An npm-style tarball holding `files` under package/."""
    data = io.BytesIO()
    with tarfile.open(fileobj=data, mode="w:gz") as archive:
        for name, content in files.items():
            info = tarfile.TarInfo(f"package/{name}")
            info.size = len(content)
            archive.addfile(info, io.BytesIO(content))
    return data.getvalue()


def integrity(data: bytes) -> str:
    return "sha512-" + base64.b64encode(hashlib.sha512(data).digest()).decode()


class WebViewerTest(unittest.TestCase):
    def setUp(self) -> None:
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.cache = Path(folder.name)
        self.files = {name: name.encode() for name in web_viewer.FILES}
        self.files["../escape"] = b"no"

    def test_the_sdk_version_has_a_checksum(self) -> None:
        self.assertIn(rerun.__version__, web_viewer.INTEGRITY)

    def test_fetch_checks_and_unpacks_only_the_viewer(self) -> None:
        data = package(self.files)
        response = mock.MagicMock()
        response.__enter__.return_value.read.return_value = data
        with (
            mock.patch.dict(web_viewer.INTEGRITY, {"1.0": integrity(data)}),
            mock.patch("urllib.request.urlopen", return_value=response),
        ):
            folder = web_viewer.fetch("1.0", self.cache)
            self.assertEqual(web_viewer.fetch("1.0", self.cache), folder)  # cached
        response.__enter__.return_value.read.assert_called_once()
        self.assertEqual(
            sorted(p.name for p in folder.iterdir()), sorted(web_viewer.FILES)
        )
        self.assertFalse((self.cache / "escape").exists())

    def test_a_bad_download_is_refused(self) -> None:
        with self.assertRaises(ValueError):
            web_viewer.verify(b"tampered", integrity(b"original"))

    def test_an_unknown_version_says_what_to_do(self) -> None:
        with self.assertRaisesRegex(ValueError, "INTEGRITY"):
            web_viewer.fetch("0.0.1", self.cache)


if __name__ == "__main__":
    unittest.main()
