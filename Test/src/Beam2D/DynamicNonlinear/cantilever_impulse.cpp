//std
#include <cmath>

//Test
#include "FEA/Test/inc/Beam2D.hpp"

//Sections
#include "Sections/inc/Rectangle.hpp"

//Materials
#include "Materials/inc/Mechanic/Uniaxial.hpp"

//Math
#include "Math/inc/Validation/Validator.hpp"

//FEA
#include "FEA/inc/Model.hpp"

#include "FEA/inc/Draw/Engine.hpp"

#include "FEA/inc/Mesh/Mesh.hpp"
#include "FEA/inc/Mesh/Nodes/DOF.hpp"
#include "FEA/inc/Mesh/Nodes/Node.hpp"
#include "FEA/inc/Mesh/Elements/Type.hpp"
#include "FEA/inc/Mesh/Elements/Mechanic/Beam2D.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"
#include "FEA/inc/Boundary/Loads/Node.hpp"
#include "FEA/inc/Boundary/Loads/LoadCase.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/DynamicNonlinear.hpp"

using dof = fea::mesh::nodes::DOF;

/*
	Cantilever under a triangular force of short duration at its end, with very large displacements.
	Data and published results: Chhang, Hjiaj, Battini and Sansour, "An energy-momentum formulation for nonlinear
	dynamics of planar co-rotating beams", ECCOMAS Congress 2016, section 4.1.
	The published displacement was read from the vector curve of figure 3 (energy-momentum method), so it is practically
	exact, and the energy after the load is the value of figure 5. The paper uses 4 elements with cubic interpolation and
	a time step of 1e-3. More elements and a smaller step are needed here.
*/

//data
static const double T = 1.00e+00;
static const double Tl = 7.50e-02;
static const uint32_t ne = 20;
static const uint32_t ns = 5000;
static const double F = 2.00e+07;
static const double L = 3.00e+00;
static const double b = 1.00e+00;
static const double h = 1.00e-01;
static const double E = 2.00e+11;
static const double r = 4.8831e+04;
static const double U = 2.9315e+07;

static double kinetic(const fea::Model& model, double A, double I, uint32_t step)
{
	double K = 0;
	const double m[] = {r * A * L / ne, r * A * L / ne, r * I * L / ne};
	const dof dofs[] = {dof::Translation_1, dof::Translation_2, dof::Rotation_3};
	for(uint32_t i = 0; i < ne; i++)
	{
		for(uint32_t j = 0; j < 3; j++)
		{
			const double v1 = model.mesh()->node(i + 0)->velocity(dofs[j], step);
			const double v2 = model.mesh()->node(i + 1)->velocity(dofs[j], step);
			K += m[j] * (v1 * v1 + v1 * v2 + v2 * v2) / 6;
		}
	}
	return K;
}

void test::beam2D::dynamic_nonlinear::cantilever_impulse(void)
{
	//data
	fea::Model model;
	sections::Rectangle section;
	materials::Uniaxial material;
	math::validation::Validator validator;
	//section
	section.width(b);
	section.height(h);
	section.compute();
	material.elastic_modulus(E);
	material.specific_mass(r);
	//nodes
	for(uint32_t i = 0; i <= ne; i++)
	{
		model.mesh()->create_node(i * L / ne, 0, 0);
	}
	//elements
	for(uint32_t i = 0; i < ne; i++)
	{
		model.mesh()->create_element(fea::mesh::elements::Type::Beam2D, {i, i + 1});
		((fea::mesh::elements::Beam2D*) model.mesh()->element(i))->section(&section);
		((fea::mesh::elements::Beam2D*) model.mesh()->element(i))->material(&material);
	}
	//supports
	model.boundary()->create_support(0, dof::Rotation_3);
	model.boundary()->create_support(0, dof::Translation_1);
	model.boundary()->create_support(0, dof::Translation_2);
	//loads
	model.boundary()->create_load_combination(0, false, 1);
	model.boundary()->create_load_case(ne, dof::Translation_2, -F);
	model.boundary()->load_case(0)->load_node(0)->time_function([](double t){ return fmax(1 - fabs(t / Tl - 1), 0); });
	//setup
	model.analysis()->solver_dynamic_nonlinear()->enable();
	model.analysis()->solver_dynamic_nonlinear()->silent(true);
	model.analysis()->solver_dynamic_nonlinear()->time_max(T);
	model.analysis()->solver_dynamic_nonlinear()->step_max(ns);
	model.analysis()->solver_dynamic_nonlinear()->load_combination(0);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().node(ne);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().dof(dof::Translation_2);
	model.analysis()->solver_dynamic_nonlinear()->convergence().tolerance(1.00e+00);
	model.analysis()->solver_dynamic_nonlinear()->convergence().type_set(math::solvers::Convergence::Type::Fixed);
	//solve
	model.solve();
	//save
	model.save_results("Test/data/Beam 2D/Dynamic Nonlinear/Cantilever Impulse");
	const double A = section.area();
	const double I = section.inertia(1);
	const fea::mesh::nodes::Node* node = model.mesh()->node(ne);
	FILE* file = fopen("Test/data/Beam 2D/Dynamic Nonlinear/Cantilever Impulse/data.txt", "w");
	for(uint32_t i = 0; i < model.analysis()->solver_dynamic_nonlinear()->step(); i++)
	{
		const double e = kinetic(model, A, I, i) + model.analysis()->solver_dynamic_nonlinear()->internal_energy_data(i);
		fprintf(file, "%+.6e %+.6e %+.6e\n", i * T / ns, node->state(dof::Translation_2, i), e);
	}
	fclose(file);
	//validator
	const double t[] = {0.20, 0.40, 0.60, 0.80, 1.00};
	const double e[] = {U, U, U, U, U};
	validator.create_item();
	validator.create_item();
	validator.item(1)->tolerance(5.00e-03);
	validator.item(1)->load_reference(t, e, 5);
	validator.item(0)->load_numeric("Test/data/Beam 2D/Dynamic Nonlinear/Cantilever Impulse/data.txt", 0, 1);
	validator.item(1)->load_numeric("Test/data/Beam 2D/Dynamic Nonlinear/Cantilever Impulse/data.txt", 0, 2);
	validator.item(0)->load_reference("Test/data/Beam 2D/Dynamic Nonlinear/Cantilever Impulse/published.dat", 0, 1);
	//validate
	validator.validate();
	//draw
	fea::draw::Engine(&model).start();
	fea::draw::Engine::plot("Test/data/Beam 2D/Dynamic Nonlinear/Cantilever Impulse/plot.gp");
}