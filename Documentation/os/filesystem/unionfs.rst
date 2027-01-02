=================
Union File System
=================

Overview
========

This directory contains the NuttX Union File System.  The Union file
system is provides a mechanism to overlay two different, mounted file
systems so that they appear as one.  In general this works like this:

  1) Mount file system 1 at some location, say ``/mnt/file1``
  2) Mount file system 2 at some location, say ``/mnt/file2``
  3) Call ``mount()`` to combine and overly ``/mnt/file1`` and ``mnt/file2``
     as a new mount point, say ``/mnt/unionfs``.

``/mnt/file1`` and ``/mnt/file2`` will disappear and be replaced by the single
mountpoint ``/mnt/unionfs``.  The previous contents under ``/mnt/file1`` and
``/mnt/file2`` will appear merged under ``/mnt/unionfs``. Files at the same
relative path in file system1 will take presence. If another file of the
same name and same relative location exists 	in file system 2, it will
not be visible because it will be occluded by the file in file system1.

See ``include/nutts/unionfs.h`` for additional information.

The Union File System is enabled by selecting the ``CONFIG_FS_UNIONFS`` option
in the NuttX configuration file.

Disclaimer:  This Union File System was certainly inspired by UnionFS
(http://en.wikipedia.org/wiki/UnionFS) and the similarity in naming is
unavoidable.  However, other than that, the NuttX Union File System
has no relationship with the UnioinFS project in specification, usage,
design, or implementation.

Uses of the Union File System
==============================

The original motivation for this file was for the use of the built-in
function file system (BINFS) with a web server.  In that case, the built
in functions provide CGI programs.  But the BINFS file system cannot hold
content.  Fixed content would need to be retained in a more standard file
system such as ROMFS.  With this Union File System, you can overly the
BINFS mountpoint on the ROMFS mountpoint, providing a single directory
that appears to contain the executables from the BINFS file system along
with the web content from the ROMFS file system.

Another possible use for the Union File System could be to augment or
replace files in a FLASH file system.  For example, suppose that you have
a product that ships with content in a ROMFS file system provided by the
on-board FLASH.  Later, you overlay that ROMFS file system with additional
files from an SD card by using the Union File System to overlay, and
perhaps replace, the ROMFS files.

Another use case might be to overlay a read-only file system like ROMFS
with a writable file system (like a RAM disk).  This should then give
to a readable/write-able file system with some fixed content.

Prefixes
========

And optional prefix may be provided with each of the file systems
combined in by the Union File System.  For example, suppose that:

* File system 1 is a ROMFS file system with prefix == NULL,
* File system 2 is a BINFS file system with prefix == "cgin-bin", and
* The union file system is mounted at ``/mnt/www``.

Then the content in the in the ROMFS file system would appear at
``/mnt/www`` and the content of the BINFS file system would appear at
``/mnt/www/cgi-gin``.

Example Configurations
======================

* ``boards/sim/sim/sim/unionfs`` - This is a simulator configuration that
  uses the Union File System test at apps/examples/unionfs.  That test
  overlays two small ROMFS file systems with many conflicts in
  directories and file names.  This is a good platform for testing the
  Union file System and apps/examples/unionfs is a good example of how to
  configure the Union File System.

* ``boards/arm/lpc17xx_40xx/lincoln60/thttpd-binfs`` - This is an example
  using the THTTPD web server.  It server up content from a Union File
  System with fixed content provided by a ROMFS file system and CGI
  content provided by a BINFS file system.

  You can see how the Union File System content directory is configured
  by logic in apps/example/thttpd/.

* ``boards/arm/lpc17xx_40xx/olimex-lpc1766stk/thttpd-binfs`` - This is
  essentially the same as the lincoln60 configuration.  It does not work,
  however, because the LPC1766 has insufficient RAM to support the THTTPD
  application in this configuration.

See the documentation pages for each of these board for additional
information about these configurations.

Writable overlays
=================

OverlayFS presents one writable upper filesystem over one lower filesystem.
The lower filesystem is never modified.  A file opened for writing is copied
to the upper filesystem before the write.  The existing ``unionfs`` filesystem
is unchanged and remains suitable for read-only unions.

With ``CONFIG_FS_UNIONFS_WRITABLE`` and ``CONFIG_FS_UIO``, select this
mode using the ``overlay`` mount option::

  mount("/dev/ram0", "/mnt/root", "romfs", MS_RDONLY, NULL)
  mount(NULL, "/mnt/rw", "tmpfs", 0, NULL)
  mkdir("/mnt/overlay", 0755)
  mount(NULL, "/mnt/overlay", "unionfs", 0,
        "overlay,lowerdir=/mnt/root,upperdir=/mnt/rw")

The overlay mount consumes the two source mountpoints, following the existing
unionfs mount convention.  Use the roots of two idle source mounts and an
existing, empty target directory.  ``workdir`` and multiple lower layers are
rejected.  The upper and lower paths must not be equal or nested inside one
another.  Unmount returns ``EBUSY`` while overlay handles remain open.

Copy-up
-------

Read-only opens use the layer containing the visible object.  A write open,
``truncate()``, or metadata change on a lower regular file creates a temporary
file in the upper filesystem, copies the contents through a 512-byte bounded
buffer, applies the supported metadata, and publishes it with the upper
filesystem's ``rename`` operation.  A write-open obtains the backing
descriptor before publishing the file.  ``O_TRUNC`` stages an empty file,
so a failed open leaves the lower contents visible.

Parent directories that already exist visibly in the lower layer are created
in the upper layer as needed.  A per-mount mutex serializes namespace changes,
file operations, copy-up and marker publication.  Directory streams do not
take a snapshot of the namespace across calls.
An already-open lower descriptor continues to read the lower object until a
mutating descriptor operation promotes it.  Promotion returns ``ESTALE`` if
the pathname has since been hidden or replaced by an upper entry.

Whiteouts and opaque directories
--------------------------------

Because the NuttX mountpoint interface has no portable xattr or device-node
operation, this implementation uses regular marker files in the upper layer:

* ``.wh.<name>`` hides a lower entry named ``<name>``.
* ``.wh..wh..opq`` suppresses lower entries below an upper directory.
* ``.ovl.<sequence>`` is a staging or cleanup name.

These names are reserved in the overlay namespace and are hidden from normal
lookup and directory enumeration.  A whiteout suppresses the lower name
while a valid upper entry can coexist with that marker.  Removing the
upper entry then leaves the lower entry hidden.  A recreated directory is
published after its opaque marker is ready.

Directory enumeration reads upper entries first, suppresses reserved markers,
and then reads lower entries while checking upper precedence and whiteouts.
It uses no unbounded duplicate-name table, at the cost of additional upper
lookups for lower entries.

A directory with only recognized empty regular marker files is retired by
renaming it to an unused staging name before deleting its markers.  A real
child or unrecognized upper entry prevents removal.  Cleanup never descends
into a directory.  A failed cleanup retains the hidden staging name for
retry before a later namespace modification or unmount.  Operations that
try to retry cleanup return its error if it still fails.

Limitations
-----------

This is a first implementation with one lower layer.  Lower-only and merged
directory renames return ``-EXDEV``.  Renaming a lower regular file first
copies it up at its original name.  The source whiteout is effective once
the backing rename removes that upper name.  If rename and rollback both
fail, the copied source and its data remain visible.

An upper filesystem must provide reliable same-filesystem rename semantics.
Power loss or a backend error after a partial on-media rename can leave
staging names that need manual inspection.  There is no on-mount scavenger.
Treat the backing layers as private to their overlay mount.  Upper entries
using the reserved marker names must be provisioned only by OverlayFS.
Case folding and lower symlink semantics depend on the backing filesystems.

Testing
-------

The regression in ``apps/testing/fs/overlayfs`` uses a generated ROMFS lower
image and a TMPFS upper in flat builds with ``CONFIG_FS_ROMFS``.  It uses
TMPFS for both layers otherwise.  The ROMFS run reads the original files
through a second read-only mount to check contents and metadata.  The suite
exercises copy-up, whiteouts, opaque directories, merged enumeration, rename,
and concurrent exclusive creation.  The implementation has no dependency
on a particular filesystem beyond the mountpoint operations it calls.

For the simulator backend matrix, run
``overlayfs_test <romfs|cromfs> <tmpfs|littlefs|vfat>``.  The configuration
must enable the selected backends, and CROMFS needs the regression fixture
as its board image.  The persistent upper tests require a disposable
``/dev/ram79``: an empty RAM disk for LittleFS, which the test formats, or a
fresh VFAT volume with long filename support and enough root directory
entries.  The tests check open descriptors across unlink and pathname
reuse, and remount persistent upper volumes to check contents and markers.

Upper operations inherit backing filesystem limits.  For example, the
NuttX FAT rename callback rejects an existing destination, and FAT12/16
fixed root directories can run out of directory entries even when blocks
remain free.  OverlayFS propagates these errors and does not remove a
rename destination as a fallback.
