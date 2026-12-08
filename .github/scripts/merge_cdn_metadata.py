"""Adds the versions in a freshly published maven repo to the version history on the CDN.

Usage: python3 merge_cdn_metadata.py <maven repo dir> <CDN base URL>

Gradle writes a maven-metadata.xml for each artifact that lists only the version it just
published. For each of those files, this downloads the same file from the CDN (for example
https://cdn.yassrobotics.com/yams/YAMS-java/maven-metadata.xml), keeps every version the CDN
already lists, adds the new ones after them, and rewrites the checksum files next to it. Uploading
the result leaves the CDN listing every version ever published there.

An artifact the CDN has never seen (a 404) keeps Gradle's file. Any other download error stops
the script, since uploading without the CDN's history would drop every older version.
"""

import hashlib
import sys
import time
import urllib.error
import urllib.request
import xml.etree.ElementTree as ET
from pathlib import Path

CHECKSUMS = {"md5": hashlib.md5, "sha1": hashlib.sha1, "sha256": hashlib.sha256, "sha512": hashlib.sha512}


def fetch(url):
    """Returns the file's bytes, or None when the CDN does not have it."""
    for attempt in range(4):
        try:
            # The CDN refuses Python's default User-Agent.
            request = urllib.request.Request(url, headers={"User-Agent": "yass-release-ci"})
            with urllib.request.urlopen(request, timeout=30) as response:
                return response.read()
        except urllib.error.HTTPError as error:
            if error.code == 404:
                return None
            if attempt == 3:
                raise
        except urllib.error.URLError:
            if attempt == 3:
                raise
        time.sleep(2 ** attempt)
    return None


def versions_of(root):
    return [v.text for v in root.findall("./versioning/versions/version")]


def merge(path, url):
    remote_bytes = fetch(url)
    if remote_bytes is None:
        print(f"{url}: not on the CDN yet, keeping {path}")
        return

    local_tree = ET.parse(path)
    local = local_tree.getroot()
    remote = ET.fromstring(remote_bytes)

    old = versions_of(remote)
    new = [v for v in versions_of(local) if v not in old]
    versions = local.find("./versioning/versions")
    for element in list(versions):
        versions.remove(element)
    for version in old + new:
        ET.SubElement(versions, "version").text = version

    ET.indent(local_tree, space="  ")
    local_tree.write(path, encoding="UTF-8", xml_declaration=True)
    data = path.read_bytes()
    for extension, algorithm in CHECKSUMS.items():
        checksum = path.with_name(f"{path.name}.{extension}")
        if checksum.exists():
            checksum.write_text(algorithm(data).hexdigest())
    print(f"{url}: {len(old)} versions on the CDN, added {', '.join(new) or 'nothing'}")


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    repo = Path(sys.argv[1])
    base = sys.argv[2].rstrip("/")
    files = sorted(repo.rglob("maven-metadata.xml"))
    if not files:
        sys.exit(f"No maven-metadata.xml under {repo}")
    for path in files:
        merge(path, f"{base}/{path.relative_to(repo).as_posix()}")


if __name__ == "__main__":
    main()
