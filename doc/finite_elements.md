\page bitsim_finite_elements_guide Finite elements

The finite element method solves a partial differential equation on a mesh, such as how heat spreads in a plate. In _bitsim_ it also plans
paths, with harmonic potentials, see \ref bitsim_path_planning_guide.

\anchor bitsim_fem_components
## The components

The directory `fem` of `src/bitsim` has the namespace `bitsim::fem`. The figure shows its components, and the main ways in which they use
each other. It is the third level of \ref bitsim_architecture "the architecture of bitsim". It is built with `ENABLE_FEM`.

\image html components_fem.svg "The components of fem" width=66%

| Component | Meant for | In the code |
| --------- | --------- | ----------- |
| Poisson problem | solving for a steady field, such as a temperature | \ref bitsim::fem::PoissonProblem "PoissonProblem" |
| Functions on a mesh | reading a solution, and how far it is from an exact one | \ref bitsim::fem::evaluate "evaluate", \ref bitsim::fem::gradient "gradient", \ref bitsim::fem::l2_error "l2_error", \ref bitsim::fem::apply_constraints "apply_constraints" |
| Element | the shape of a solution inside a cell | \ref bitsim::fem::q1::values "q1::values", \ref bitsim::fem::q1::reference_gradients "q1::reference_gradients" |
| Quadrature | integrating over a cell | \ref bitsim::fem::gauss_legendre "gauss_legendre", \ref bitsim::fem::gauss_legendre_2d "gauss_legendre_2d" |

## Examples

- Heat in a plate: \ref bitsim_example_heat_conduction
- Planning with a harmonic potential: \ref bitsim_example_harmonic_potential
