## Contributing

[issue-url]: https://github.com/control-toolbox/OptimalControlModels.jl/issues
[first-good-issue-url]: https://github.com/control-toolbox/OptimalControlModels.jl/contribute

If you think you found a bug or if you have a feature request / suggestion, feel free to open an [issue][issue-url].
Before opening a pull request, please start an issue or a discussion on the topic.

Contributions are welcomed, check out [how to contribute to a GitHub project](https://docs.github.com/en/get-started/exploring-projects-on-github/contributing-to-a-project). If it is your first contribution, you can also check [this first contribution tutorial](https://github.com/firstcontributions/first-contributions). You can find first good issues (if any 🙂) [here][first-good-issue-url]. You may find other packages to contribute to at the [control-toolbox organization](https://github.com/control-toolbox).

If you want to ask a question, feel free to start a discussion [here](https://github.com/orgs/control-toolbox/discussions). This forum is for general discussion about this repository and the [control-toolbox organization](https://github.com/control-toolbox).

### Extending OptimalControlModels

New constraint kinds, cost terms, dynamics forms and arguments are added by new types and methods, from your own package: see the developer guide of the documentation.

A new kind of problem (a domain such as quantum control, with its own state, model type and statements of `@def`) is a **domain submodule** of this package, like `OptimalControlModels.Quantum`. Proposals are welcome, from a fork of this repository:

1. Open an issue first, describing the problems covered, the state and the syntax.
2. Start from the minimal domain `test/domains/MatrixDomain.jl`, and read the chapter "Adding a domain submodule" of the developer guide.
3. Open a pull request from your fork, with the submodule in `src/<Domain>/`, its tests and its documentation page. The submodule uses the public API and the domain interface (`OptimalControlModels.DOMAIN_INTERFACE`) only; the guard test of `test/test_meta.jl` checks it.
4. Expect a review of the scope (one kind of problem, nothing about solving), of the use of the domain interface (a new internal name it needs is discussed in the pull request, and added to the interface with a note in `CHANGELOG.md` and `BREAKING.md`), and of the tests and documentation.

The domain interface is not public: it may change in any release. Every change is recorded in `CHANGELOG.md` and `BREAKING.md`, with the code to change, and the domain submodules of this repository are updated in the same pull request.

---

## Developer Resources

The [ct-conventions](https://github.com/control-toolbox/ct-conventions) repository (coding rules, method, plan template) is pinned to a SemVer release tag in `AGENTS.md` ("Pinned version"). Read it from a local clone in `.ct-conventions/`, which git ignores; `AGENTS.md` gives the clone command.

It is not a git submodule: `Pkg.add` on Julia 1.10 fails on a package whose tree contains one (`cannot get submodules without a working tree`). To bump it, change the tag in `AGENTS.md` (the "Pinned version" line and the clone command), then re-clone.
