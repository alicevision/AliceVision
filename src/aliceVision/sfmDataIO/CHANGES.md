# SfmDataIO Changelog

List of changes to the file formats ABC (Alembic), SFM (JSON) and USD.


## How to change the file format

The readers only know the current version. Older files are upgraded one version at a time before being read, by an ordered
`MigrationChain` of migrations (see `formatVersion.hpp`).

1. Increment `ALICEVISION_SFMDATAIO_VERSION_REVISION` in `sfmDataIO.hpp`.
2. Update the writers and the readers for the new layout only, without any check of the version.
3. For each format whose older files need a conversion, add a class implementing `IMigration` for the new version, and append it
   to the chain in `jsonMigration.cpp`, `AlembicMigration.cpp` or `usdMigration.cpp`.

Never edit an existing migration: it targets its own version, not the current one.


## Develop Version

### File Version 1.2.15
- USD: The focal length and the initial focal length are now in millimeters, as in JSON. They are stored in `av:focalLength`, `av:initialFocalLength` and `av:pixelRatio`. `av:focalLengthPix` and `av:initialScale` are deprecated: they are still written for older AliceVision versions, but not read anymore.

### File Version 1.2.1
- The principal point (the projection of the optical center) is now relative to the center of image (and no more to the top-left corner). It is defined in pixel coordinates in all cases.

### File Version 1.2.0
- Split focal length on x and y


## Release 2.4.0 (2021/02/26)

### File Version 1.2


