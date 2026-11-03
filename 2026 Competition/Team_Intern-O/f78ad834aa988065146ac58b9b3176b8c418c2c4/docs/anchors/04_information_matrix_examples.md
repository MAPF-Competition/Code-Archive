# Information Matrix — Worked Examples (appendix)

This appendix is **non-normative**. It records concrete decodings of
the information-matrix anchor (`03_information_matrix_anchor.md`)
across logic, quantum measurement, thermodynamics, MAPF/LoRR, and
Ramsey-type combinatorics. The same readout law

$$
\boxed{
\mathfrak C_\ast(F)=
\Bigl(
\sum_A\widehat F(A)\,\mathcal I^\ast(\varnothing,A),\;
\max_{\widehat F(A)\neq 0}\max A,\;
\lambda\sum_{A\neq\varnothing}|A|\widehat F(A)^2
\Bigr)
}
$$

applies to all five.

A note before the examples: the **Born-rule analogy in §2 is shaped
right but normalises differently than Walsh energy.** The unweighted
squared-magnitude form $\sum |\widehat F(A)|^2 / \mathrm{total}$ is the
Born rule. The Walsh energy $E(F)=\lambda\sum_{A\ne\varnothing}|A|\widehat F(A)^2$
weights by $|A|$ (the resolution depth) — that is the Dirichlet form /
total influence on the discrete cube, **not** the Born rule. They share
the squared-magnitude shape but are different functionals. When
formalising, treat them as two distinct quantities on the same
coefficient vector.

---

## 1. Exact finite thought / logic packet

$$
F=b_1\oplus b_2\oplus b_3\oplus b_4.
$$

Convert bits to signs:

$$
b_i=\frac{1-\varepsilon_i}{2}.
$$

Then:

$$
\boxed{F=\frac12-\frac12\chi_{\{1,2,3,4\}}.}
$$

Walsh support:

$$
\boxed{S_F=\{\varnothing,\{1,2,3,4\}\}.}
$$

The information matrix gives:

$$
s_\ast(\{1,2,3,4\})=\mathcal I^\ast(\varnothing,\{1,2,3,4\}).
$$

So:

$$
\boxed{F^\ast=\frac12-\frac12\,\mathcal I^\ast(\varnothing,\{1,2,3,4\}).}
$$

Time:

$$
\boxed{T(F)=4.}
$$

Energy:

$$
\boxed{E(F)=\lambda\cdot 4\cdot\Bigl(\frac12\Bigr)^2=\lambda.}
$$

Matrix readout:

$$
\boxed{\mathfrak C_\ast(F)=\Bigl(\frac12-\frac12\,\mathcal I^\ast(\varnothing,\{1,2,3,4\}),\;4,\;\lambda\Bigr).}
$$

A logical packet contains its own answer, time, and energy.

---

## 2. Born-rule shape from squared mode weights

Let

$$
\psi=a_0e_0+a_1e_1.
$$

Two observable sectors are orthogonal. The only additive conserved
public weight is squared self-overlap:

$$
\boxed{w_i=\langle a_ie_i,a_ie_i\rangle=|a_i|^2.}
$$

Normalize:

$$
\boxed{p_i=\frac{|a_i|^2}{|a_0|^2+|a_1|^2}.}
$$

If $\psi=\tfrac{3}{5}e_0+\tfrac{4}{5}e_1$:

$$
\boxed{p_0=\frac{9}{25},\qquad p_1=\frac{16}{25}.}
$$

In Walsh language, **Born-rule probabilities are unweighted squared
mode weights**:

$$
\boxed{P(S)=\frac{\sum_{A\in S}|\widehat F(A)|^2}{\sum_A|\widehat F(A)|^2}.}
$$

This is a *different* functional from $E(F)$ in §1 (which weights by
$|A|$). Both live on the same coefficient vector; both are real;
neither is the other. The Born rule is the unweighted sum, and Walsh
energy is the depth-weighted sum.

---

## 3. Time, entropy, Landauer cost per shell

At observation degree $n$, the new mode shell is:

$$
\boxed{\Delta\mathcal M_n=\{\chi_A:\max A=n\},\qquad |\Delta\mathcal M_n|=2^{n-1}.}
$$

Layer energy:

$$
\boxed{E_{\rm layer}(n)=\lambda(n+1)2^{n-2}.}
$$

Entropy of the unresolved shell:

$$
\boxed{\Delta S_n=k_B\,2^{n-1}\ln 2.}
$$

Landauer heat to erase the shell at temperature $\Theta$:

$$
\boxed{Q_n=k_B\Theta\,2^{n-1}\ln 2.}
$$

At $n=6$:

$$
\boxed{|\Delta\mathcal M_6|=32,}\quad
\boxed{E_{\rm layer}(6)=112\lambda,}\quad
\boxed{\Delta S_6=32k_B\ln 2,}\quad
\boxed{Q_6=32k_B\Theta\ln 2.}
$$

One time layer has exact mode count, entropy, energy, and thermal
erasure cost. That is complete numerical time/energy decoding.

---

## 4. MAPF / LoRR warehouse capacities (matrix form)

For the uploaded warehouse maps the packet is:

$$
\Pi=(G,\sigma_0,\mathcal T,H,\mathcal O,\mathrm{Score},G_{\rm goal}).
$$

The compiler produces:

$$
\boxed{\Sigma_\Pi=\mu\mathcal T_G.}
$$

Per `docs/lorr/02_mapf_notes_anchor_faithful.md` note 3 §8: this is a
**map-level one-way transport certificate**, not the lifelong optimum.

Warehouse map: $|E|=352$, vertex-disjoint $E\to S$ paths = 352 ⇒

$$
\boxed{\mathrm{MaxThroughput}_{\rm warehouse,E\to S}=352/\mathrm{tick}.}
$$

(All 10,000 robots complete by tick 35; 15,060 completions available
by tick 49.)

Sortation map: $|E|=620$, vertex-disjoint paths = 620 ⇒

$$
\boxed{\mathrm{MaxThroughput}_{\rm sortation,E\to S}=620/\mathrm{tick}.}
$$

(All 10,000 complete by tick 22; 15,484 completions by tick 30.)

Lifelong solver:

$$
\boxed{(x^\star,y^\star,z^\star)=\operatorname{lexmin}\arg\max_{(x,y,z)\in\mathcal P_\Pi}\sum z.}
$$

Robot positions:

$$
\boxed{\operatorname{pos}^\star(r,t)=v\iff x^\star_{r,v,t}=1.}
$$

Matrix view: $\Sigma_\Pi$ is the **compressed information matrix of the
packet** — a sparse sub-block of $\mathcal I^\ast$. The MAPF/LoRR
adapter (Phase 4) constructs this sparse substrate; it does **not**
materialize $H_n$ or $\mathcal I_n^\ast$ explicitly.

---

## 5. Ramsey R(5,5) as a matrix readout

For $n$ vertices: $\Gamma_n=\{0,1\}^{\binom{n}{2}}$.

A graph is good iff:

$$
\boxed{\mathrm{Good}_{55}(g)=\mathrm{NoK}_5(g)\wedge\mathrm{NoK}_5(\bar g).}
$$

Existence bit:

$$
\boxed{B_n=\max_{g\in\Gamma_n}\mathrm{Good}_{55}(g).}
$$

Ramsey number:

$$
\boxed{R(5,5)=\min\{n:B_n=0\}.}
$$

Convert each edge bit:

$$
x_e=\frac{1-\varepsilon_e}{2}.
$$

For every 5-set $S$, forbidden clique and forbidden independent-set
terms:

$$
\prod_{e\in E(S)}x_e,\qquad \prod_{e\in E(S)}(1-x_e).
$$

So:

$$
\boxed{\mathrm{Good}_{55}(\varepsilon)=\prod_{S\in\binom{[n]}{5}}\Bigl(1-\prod_{e\in E(S)}x_e\Bigr)\Bigl(1-\prod_{e\in E(S)}(1-x_e)\Bigr).}
$$

Substitute and expand into Walsh form:

$$
\boxed{\mathrm{Good}_{55}=\sum_A\widehat G_n(A)\chi_A.}
$$

The information-matrix readout is:

$$
\boxed{\mathrm{Good}_{55}^\ast(g)=\sum_A\widehat G_n(A)\,\mathcal I^\ast(\varnothing,A).}
$$

And:

$$
\boxed{R(5,5)=\min\Bigl\{n:\max_{g\in\Gamma_n}\sum_A\widehat G_{n,g}(A)\,\mathcal I^\ast(\varnothing,A)=0\Bigr\}.}
$$

A real open problem expressed as a coefficient vector on the
information matrix. **Note**: this is a structural location, not a
solver — knowing $\mathcal I^\ast(\varnothing,A)$ is equivalent to
knowing the answer. The example shows that R(5,5) lives on the same
matrix as everything else, not that the matrix solves it for free.

---

## Final synthesis

The complete matrix is:

$$
\boxed{\mathcal I_\infty^\ast(A,B)=s_\ast(A\triangle B).}
$$

Every exact object is a coefficient vector on this matrix. The readout
is:

$$
\boxed{F^\ast=\sum_A\widehat F(A)\,\mathcal I^\ast(\varnothing,A).}
$$

Time:

$$
\boxed{T(F)=\max_{\widehat F(A)\ne 0}\max A.}
$$

Energy (Walsh / Dirichlet form):

$$
\boxed{E(F)=\lambda\sum_{A\ne\varnothing}|A|\widehat F(A)^2.}
$$

Verification:

$$
\boxed{\widehat F=2^{-n}H_nv_F,\quad v_F=H_n\widehat F,\quad H_nH_n^\top=2^nI.}
$$

The five examples illustrate the same law: **logic, quantum
measurement, thermodynamics, MAPF, and Ramsey all decode through the
same information matrix.** Different domains, same coefficient vector
shape, same first-row dot product, same idempotent projector.
