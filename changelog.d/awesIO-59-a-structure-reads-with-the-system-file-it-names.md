### Changed

- BREAKING: a `SystemDefinition` holds a structure and the awesIO system file it names. The materials and the tethers as whole components are the system's: `SystemDefinition(document, system_document)`, `from_yaml(text, system_text)` and `from_json(text, system_text)` take both documents, `load_structure(path)` reads the system file the structure names beside it and refuses one whose hash is not the structure's `metadata.system_sha`, and reading refuses a tether whose segments name another material than the system's tether, do not repeat its diameter or do not add up to its length. `Metadata` gains `system` and `system_sha`; `SystemDefinition` gains `system_metadata`, `system_tethers` and `system_extras`.

### Added

- `system_document` writes a definition's system document, `save_structures` writes one system file and each structure beside it, and `system_sha` hashes a system file. `load_authoring` gives the system each tether, with its segments' length, diameter and material.
