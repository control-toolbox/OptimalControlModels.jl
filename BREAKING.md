# Breaking Changes

This file lists the breaking changes of OptimalControlModels, with the code to change. The other changes are in [CHANGELOG.md](CHANGELOG.md).

## Non-breaking note (Unreleased)

- **First release**: there is no earlier stable version, so nothing breaks. No migration required.

## Changes before the first stable release (Unreleased)

These change the behaviour of the beta versions (v0.0.x); no stable version is affected.

- **Missing methods of an extension interface** throw a `NotImplemented` instead of an `IncorrectArgument`. Code that catches them changes `e isa IncorrectArgument` into `e isa NotImplemented` (or `e isa OCMException` for both).
- **`IncorrectArgument` has five fields**: `reason`, `got`, `expected`, `suggestion`, `context`. The keyword constructor `IncorrectArgument(reason; suggestion, context)` is unchanged; a call of the positional constructor with three strings becomes `IncorrectArgument(reason; suggestion, context)`.
