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

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/DynamicNonlinear.hpp"

using dof = fea::mesh::nodes::DOF;

/*
	Cantilever rolled into a full circle, as in the static example of the end moment 2 * pi * EI / L, and suddenly
	released from there. It unrolls and whips around the straight position.
	The rolled beam has constant curvature and no axial or shear strain, so its internal energy is 2 * pi^2 * EI / L.
	There are no loads or damping, so the kinetic energy K is this value minus the internal energy U at any time. This
	line K(U) is validated, provided that all the steps are computed.
*/

//data
static const double T = 1.00e+00;
static const uint32_t ne = 40;
static const uint32_t ns = 8000;
static const double L = 1.00e+00;
static const double d = 2.00e-02;
static const double E = 1.00e+07;
static const double r = 1.10e+03;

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

void test::beam2D::dynamic_nonlinear::unrolling_cantilever(void)
{
	//data
	fea::Model model;
	sections::Rectangle section;
	materials::Uniaxial material;
	math::validation::Validator validator;
	//section
	section.width(d);
	section.height(d);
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
	//initials
	const double R = L / 2 / M_PI;
	for(uint32_t i = 1; i <= ne; i++)
	{
		const double x = i * L / ne;
		model.boundary()->create_initial(i, dof::Rotation_3, x / R, 0);
		model.boundary()->create_initial(i, dof::Translation_1, R * sin(x / R) - x, 0);
		model.boundary()->create_initial(i, dof::Translation_2, R * (1 - cos(x / R)), 0);
	}
	//setup
	model.analysis()->solver_dynamic_nonlinear()->enable();
	model.analysis()->solver_dynamic_nonlinear()->silent(true);
	model.analysis()->solver_dynamic_nonlinear()->time_max(T);
	model.analysis()->solver_dynamic_nonlinear()->step_max(ns);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().node(ne);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().dof(dof::Rotation_3);
	model.analysis()->solver_dynamic_nonlinear()->convergence().tolerance(1.00e-06);
	model.analysis()->solver_dynamic_nonlinear()->convergence().type_set(math::solvers::Convergence::Type::Fixed);
	//solve
	model.solve();
	//save
	model.save_results("Test/data/Beam 2D/Dynamic Nonlinear/Unrolling Cantilever");
	const double A = section.area();
	const double I = section.inertia(1);
	const double U0 = 2 * M_PI * M_PI * E * I / L;
	const fea::mesh::nodes::Node* node = model.mesh()->node(ne);
	const uint32_t step = model.analysis()->solver_dynamic_nonlinear()->step();
	FILE* file = fopen("Test/data/Beam 2D/Dynamic Nonlinear/Unrolling Cantilever/data.txt", "w");
	for(uint32_t i = 0; i < step; i++)
	{
		const double K = kinetic(model, A, I, i);
		const double U = model.analysis()->solver_dynamic_nonlinear()->internal_energy_data(i);
		const double u = node->state(dof::Translation_1, i), v = node->state(dof::Translation_2, i);
		fprintf(file, "%+.6e %+.6e %+.6e %+.6e %+.6e\n", i * T / ns, U / U0, K / U0, L + u, v);
	}
	fclose(file);
	//validator
	validator.create_item();
	validator.item(0)->tolerance(2.00e-03);
	validator.item(0)->function([](double U){ return 1 - U; });
	validator.item(0)->load_numeric("Test/data/Beam 2D/Dynamic Nonlinear/Unrolling Cantilever/data.txt", 1, 2);
	//validate
	if(step == ns + 1) validator.validate(); else printf("The analysis stopped at step %d!\n", step);
	//draw
	fea::draw::Engine(&model).start();
	fea::draw::Engine::plot("Test/data/Beam 2D/Dynamic Nonlinear/Unrolling Cantilever/plot.gp");
}