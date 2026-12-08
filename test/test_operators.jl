using LinearAlgebra
using OptimalControlModels.Quantum:
    LocalOperator, OperatorFamily, operator_parts, operator_families, embed

Id(n) = Matrix{ComplexF64}(I, n, n)
# fixed matrices without symmetry, so that an exchange of sites or indices is seen
gen(n, s) = [cos(s + 3i + 7j) + im * sin(2s + 5i - j) for i in 1:n, j in 1:n]
comm(A, B) = A * B - B * A

@testset "spin matrices" begin
    X, Y, Z = spin_matrices(2)
    @test X == [0 1; 1 0] / 2
    @test Y == [0 -im; im 0] / 2
    @test Z == [1 0; 0 -1] / 2
    X, Y, Z = spin_matrices(3)
    @test X ≈ [0 1 0; 1 0 1; 0 1 0] / sqrt(2)
    @test Z == Diagonal([1, 0, -1])
    for d in 1:6
        X, Y, Z = spin_matrices(d)
        S = (d - 1) / 2
        for M in (X, Y, Z)
            @test M == M'
            @test abs(tr(M)) < 1e-14
        end
        @test comm(X, Y) ≈ im * Z atol = 1e-13
        @test comm(Y, Z) ≈ im * X atol = 1e-13
        @test comm(Z, X) ≈ im * Y atol = 1e-13
        @test X^2 + Y^2 + Z^2 ≈ S * (S + 1) * Id(d) atol = 1e-13
    end
    @test eltype(spin_matrices(Float32, 3)[1]) == ComplexF32
    @test abs(tr(spin_matrices(BigFloat, 3)[1]^2) - 2) < 1e-70
    @test_throws IncorrectArgument spin_matrices(0)
end

@testset "ladder matrix" begin
    a = ladder_matrix(4)
    @test a' * a ≈ Diagonal(0:3)
    @test a * basis_state([4], (2,)) ≈ sqrt(2) * basis_state([4], (1,))
    @test iszero(a * basis_state([4], (0,)))
    @test eltype(ladder_matrix(Float32, 3)) == ComplexF32
    @test_throws IncorrectArgument ladder_matrix(0)
end

@testset "basis states" begin
    d = [3, 2, 2]
    e(n, k) = Id(n)[:, k + 1]
    @test basis_state(d, (2, 0, 1)) == kron(e(3, 2), e(2, 0), e(2, 1))
    @test basis_states(d, [(0, 0, 1), (1, 1, 0)]) ==
        [basis_state(d, (0, 0, 1)) basis_state(d, (1, 1, 0))]
    @test size(basis_states(d, [(0, 0, 0)])) == (12, 1)
    @test_throws IncorrectArgument basis_state(d, (0, 2, 0))
    @test_throws IncorrectArgument basis_state(d, (-1, 0, 0))
    @test_throws IncorrectArgument basis_state(d, (0, 0))
    @test_throws IncorrectArgument basis_state(Int[], ())
end

@testset "embed against kron" begin
    d = [3, 2, 4]
    A, B, C = gen(3, 1), gen(2, 2), gen(4, 3)
    @test embed(B, 2, 1:3, d) == kron(Id(3), B, Id(4))
    @test embed(kron(A, C), (1, 3), 1:3, d) == kron(A, Id(2), C)
    @test embed(kron(C, A), (3, 1), 1:3, d) ≈ kron(A, Id(2), C)
    @test embed(kron(C, A, B), (3, 1, 2), 1:3, d) ≈ kron(A, B, C)
    @test embed(kron(B, C, A), (2, 3, 1), 1:3, d) ≈ kron(A, B, C)
    @test embed(kron(A, B), (1, 2), (2, 1), d) ≈ kron(B, A)
    @test embed(B, 2, (3, 2), d) ≈ kron(Id(4), B)
    # a matrix that is not a product
    W = gen(12, 5)
    @test embed(embed(W, (3, 1), (1, 3), d), (1, 3), (3, 1), d) == W
    @test_throws IncorrectArgument embed(B, 2, (1, 3), d)
    @test_throws IncorrectArgument embed(B, 1, 1:3, d)
    @test_throws IncorrectArgument embed(B, 4, 1:4, d)
end

@testset "algebra against full matrices" begin
    d = [3, 2, 4]
    A, B, C = gen(3, 1), gen(2, 2), gen(4, 3)
    P, Q, R = (LocalOperator(d, k, M) for (k, M) in enumerate((A, B, C)))
    W = LocalOperator(d, (3, 1), gen(12, 4))
    ops = (P, Q, R, W, P + Q, P * R - 2Q, W + 1)
    for p in ops, q in ops
        @test Matrix(p + q) ≈ Matrix(p) + Matrix(q)
        @test Matrix(p - q) ≈ Matrix(p) - Matrix(q)
        @test Matrix(p * q) ≈ Matrix(p) * Matrix(q)
    end
    for p in ops
        @test Matrix(p') ≈ Matrix(p)'
        @test Matrix(-p) == -Matrix(p)
        @test +p == p
        @test Matrix((2 - im) * p) ≈ (2 - im) * Matrix(p)
        @test p * 3 == 3 * p
        @test Matrix(p / 3) ≈ Matrix(p) / 3
        @test Matrix(p^0) == Id(24)
        @test Matrix(p^3) ≈ Matrix(p)^3
        @test Matrix(1 - p) ≈ I - Matrix(p)
        @test Matrix(p - 2) ≈ Matrix(p) - 2I
        @test p + I == p + 1 && I + p == 1 + p && I - p == 1 - p && p - 2I == p - 2
    end
    @test_throws IncorrectArgument P^-1
    @test_throws IncorrectArgument P + LocalOperator([3, 2], 1, A)
    @test_throws IncorrectArgument P * LocalOperator([3, 2], 1, A)
end

@testset "parts" begin
    d = [2, 2, 2]
    X, Y, Z = operator_families(d, spin_matrices, 3)
    x, y, z = spin_matrices(2)
    # sites sorted, whatever the order of the factors
    @test operator_parts(Z[3] * X[1]) == [[1, 3] => kron(x, z)]
    @test Z[3] * X[1] == X[1] * Z[3]
    # the order is kept on one site
    @test operator_parts(X[2] * Y[2]) == [[2] => x * y]
    @test X[2] * Y[2] != Y[2] * X[2]
    # one part per set of sites, in order of appearance
    H = X[1] * X[2] + Z[3] + Y[1] * Y[2]
    @test first.(operator_parts(H)) == [[1, 2], [3]]
    @test operator_parts(H)[1][2] == kron(x, x) + kron(y, y)
    @test first.(operator_parts((1 - Z[1]) / 2)) == [Int[], [1]]
    # equality does not depend on the order, and agrees with the hash
    @test X[1] + Z[2] == Z[2] + X[1]
    @test hash(X[1] + Z[2]) == hash(Z[2] + X[1])
    @test X[1] != X[2]
    # no shared memory
    P = X[1]
    operator_parts(P)[1][2] .= 0
    @test P == X[1]
    Q = P + Z[2]
    Q + P
    @test Q == X[1] + Z[2] && P == X[1]
    M = [1.0 0; 0 2]
    P = LocalOperator(d, 1, M)
    M .= 0
    @test operator_parts(P)[1][2] == [1 0; 0 2]
    # number types
    @test operator_parts(LocalOperator(d, 1, [1 0; 0 1]))[1][2] isa Matrix{ComplexF64}
    big_x = LocalOperator(d, 1, spin_matrices(BigFloat, 2)[1])
    @test big_x * Z[2] isa LocalOperator{Complex{BigFloat}}
    @test Float32(2) * LocalOperator(d, 1, spin_matrices(Float32, 2)[1]) isa
        LocalOperator{ComplexF32}
    @test sprint(show, H) ==
        "LocalOperator on sites of dimensions (2, 2, 2), with 2 parts: (1, 2), (3)"
    @test occursin("identity", sprint(show, 1 - Z[1]))
end

@testset "families" begin
    # one name, and the size of each site
    d = [3, 2, 4]
    X, Y, Z = operator_families(d, spin_matrices, 3)
    for k in 1:3
        @test operator_parts(Z[k]) == [[k] => spin_matrices(d[k])[3]]
    end
    @test operator_parts(Z[1] * Z[2])[1][2] ==
        kron(spin_matrices(3)[3], spin_matrices(2)[3])
    a = OperatorFamily(d, ladder_matrix)
    @test Matrix(a[1]' * a[1] * Z[2]) ≈ kron(Diagonal(0:2), spin_matrices(2)[3], Id(4))
    # a matrix fits the sites of its size
    n = OperatorFamily(d, [0 0; 0 1])
    @test operator_parts(n[2])[1][2] == [0 0; 0 1]
    @test_throws IncorrectArgument n[1]
    # a matrix on two sites
    M = gen(6, 1)
    W = OperatorFamily([3, 2], M)
    @test Matrix(W[1, 2]) == M
    @test_throws IncorrectArgument W[1]
    W = OperatorFamily([2, 2], kron(gen(2, 1), gen(2, 2)))
    @test Matrix(W[2, 1]) ≈ kron(gen(2, 2), gen(2, 1))
    # errors
    @test_throws IncorrectArgument Z[0]
    @test_throws IncorrectArgument Z[4]
    @test_throws IncorrectArgument Z[1, 2]
    @test_throws IncorrectArgument W[1, 1]
    @test_throws IncorrectArgument operator_families(d, spin_matrices, 2)[1][1]
    @test_throws IncorrectArgument operator_families(d, ladder_matrix, 2)[1][1]
    @test_throws IncorrectArgument OperatorFamily(d, spin_matrices)[1]
    @test_throws IncorrectArgument OperatorFamily([2, 0], ladder_matrix)
    e = try
        W = OperatorFamily([3, 2], gen(4, 1))
        W[1, 2]
    catch err
        err
    end
    @test e.reason ==
        "the matrix is 4 × 4, and the sites (1, 2) have dimensions (3, 2), hence 6 × 6"
end

@testset "Heisenberg chain" begin
    p = 4
    X, Y, Z = operator_families(fill(2, p), spin_matrices, 3)
    H = sum(X[a] * X[a + 1] + Y[a] * Y[a + 1] + Z[a] * Z[a + 1] for a in 1:(p - 1))
    @test first.(operator_parts(H)) == [[1, 2], [2, 3], [3, 4]]
    M = Matrix(H)
    @test M == M'
    # total spin conserved; ferromagnetic energy (p - 1)/4, ground state of 4 spins 1/2
    for F in (X, Y, Z)
        @test norm(comm(M, Matrix(sum(F[a] for a in 1:p)))) < 1e-14
    end
    λ = eigvals(Hermitian(M))
    @test maximum(λ) ≈ (p - 1) / 4
    @test minimum(λ) ≈ -(3 + 2sqrt(3)) / 4
end

@testset "arguments of a wrong type, identity, hash" begin
    P = LocalOperator([2, 2], 1, [1 0; 0 -1])
    for f in (
        () -> spin_matrices(2.0),
        () -> spin_matrices(Float32, 2.0),
        () -> ladder_matrix(2.5),
        () -> ladder_matrix(Float32, 2.5),
        () -> P^0.5,
        () -> P / P,
        () -> 2 / P,
        () -> P + ones(4, 4),
        () -> ones(4, 4) - P,
        () -> P * ones(4, 4),
        () -> P / ones(4, 4),
        () -> ones(4, 4) / P,
        () -> LinearAlgebra.I / P,
        () -> [1, 0, 0, 0] / P,
        () -> basis_state([2, 2], (0.0, 1.0)),
        () -> Matrix(LocalOperator(fill(2, 40), 1, [1 0; 0 1])),
        () -> Matrix(LocalOperator(fill(2, 80), 1, [1 0; 0 1])),
    )
        @test_throws IncorrectArgument f()
    end
    @test P * LinearAlgebra.I == P == LinearAlgebra.I * P == P / LinearAlgebra.I
    Q = -LocalOperator([2, 2], 1, [-1 0; 0 1])
    @test P == Q && hash(P) == hash(Q) && length(Set([P, Q])) == 1
end
