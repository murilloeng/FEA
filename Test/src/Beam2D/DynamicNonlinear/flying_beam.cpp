//std
#include <cmath>
#include <vector>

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
	Very flexible beam without supports, thrown by a force and a moment that act on one end for a short time (after the
	flying spaghetti of Simo and Vu-Quoc, with other data). It flies away while it turns and bends.
	There is no exact solution for the shape, but the global balances are exact at any time:
		the linear momentum is the impulse of the force, known in closed form
		the angular momentum is the impulse of the moment and of the force at its current position
		the kinetic plus the internal energy is the work of the force and of the moment
	The three balances are validated. After the loads vanish the three quantities remain constant.
*/

//data
static const double T = 2.00e+00;
static const double Tl = 5.00e-01;
static const double F0 = 2.00e+00;
static const double M0 = 1.00e-01;
static const uint32_t ne = 30;
static const uint32_t ns = 4000;
static const double L = 1.00e+00;
static const double d = 2.00e-02;
static const double E = 1.00e+06;
static const double r = 1.10e+03;

static double load(double t)
{
	return t < Tl ? pow(sin(M_PI * t / Tl), 2) : 0;
}
static double impulse(double t)
{
	return t < Tl ? F0 * (t / 2 - Tl / 4 / M_PI * sin(2 * M_PI * t / Tl)) : F0 * Tl / 2;
}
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

void test::beam2D::dynamic_nonlinear::flying_beam(void)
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
	//loads
	model.boundary()->create_load_case();
	model.boundary()->create_load_combination(0, false, 1);
	model.boundary()->load_case(0)->create_load_node(0, dof::Translation_2, F0);
	model.boundary()->load_case(0)->create_load_node(0, dof::Rotation_3, M0);
	model.boundary()->load_case(0)->load_node(0)->time_function(load);
	model.boundary()->load_case(0)->load_node(1)->time_function(load);
	//setup
	model.analysis()->solver_dynamic_nonlinear()->enable();
	model.analysis()->solver_dynamic_nonlinear()->silent(true);
	model.analysis()->solver_dynamic_nonlinear()->time_max(T);
	model.analysis()->solver_dynamic_nonlinear()->step_max(ns);
	model.analysis()->solver_dynamic_nonlinear()->load_combination(0);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().node(ne);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().dof(dof::Translation_2);
	model.analysis()->solver_dynamic_nonlinear()->convergence().tolerance(1.00e-06);
	model.analysis()->solver_dynamic_nonlinear()->convergence().type_set(math::solvers::Convergence::Type::Fixed);
	//solve
	model.solve();
	//save
	model.save_results("Test/data/Beam 2D/Dynamic Nonlinear/Flying Beam");
	//balances
	double H = 0, W = 0;
	const double A = section.area();
	const double I = section.inertia(1);
	const double m = r * A * L / ne;
	FILE* file = fopen("Test/data/Beam 2D/Dynamic Nonlinear/Flying Beam/data.txt", "w");
	for(uint32_t i = 0; i < model.analysis()->solver_dynamic_nonlinear()->step(); i++)
	{
		//momentum
		double p = 0, h = 0;
		for(uint32_t j = 0; j < ne; j++)
		{
			for(uint32_t k = 0; k < 4; k++)
			{
				const double c = k == 0 || k == 3 ? m / 3 : m / 6;
				const fea::mesh::nodes::Node* n1 = model.mesh()->node(j + k / 2);
				const fea::mesh::nodes::Node* n2 = model.mesh()->node(j + k % 2);
				const double x1 = n1->position()[0] + n1->state(dof::Translation_1, i);
				const double x2 = n1->position()[1] + n1->state(dof::Translation_2, i);
				p += c * n2->velocity(dof::Translation_2, i);
				h += c * (x1 * n2->velocity(dof::Translation_2, i) - x2 * n2->velocity(dof::Translation_1, i));
				h += c * I / A * n2->velocity(dof::Rotation_3, i);
			}
		}
		//loads
		if(i != 0)
		{
			const fea::mesh::nodes::Node* node = model.mesh()->node(0);
			const double fa = load((i - 1) * T / ns), fb = load(i * T / ns);
			const double ua = node->state(dof::Translation_1, i - 1), ub = node->state(dof::Translation_1, i);
			const double va = node->state(dof::Translation_2, i - 1), vb = node->state(dof::Translation_2, i);
			const double qa = node->state(dof::Rotation_3, i - 1), qb = node->state(dof::Rotation_3, i);
			W += (fa + fb) / 2 * (F0 * (vb - va) + M0 * (qb - qa));
			H += (fa * (M0 + F0 * ua) + fb * (M0 + F0 * ub)) / 2 * T / ns;
		}
		//save
		const double K = kinetic(model, A, I, i);
		const double U = model.analysis()->solver_dynamic_nonlinear()->internal_energy_data(i);
		fprintf(file, "%+.6e %+.6e %+.6e %+.6e %+.6e %+.6e %+.6e\n", i * T / ns, p, h, K + U, H, W, U);
	}
	fclose(file);
	//validator
	for(uint32_t i = 0; i < 3; i++)
	{
		validator.create_item();
		validator.item(i)->tolerance(1.00e-03);
		validator.item(i)->load_numeric("Test/data/Beam 2D/Dynamic Nonlinear/Flying Beam/data.txt", 0, i + 1);
		if(i == 0) validator.item(i)->function(impulse);
		if(i != 0) validator.item(i)->load_reference("Test/data/Beam 2D/Dynamic Nonlinear/Flying Beam/data.txt", 0, i + 3);
	}
	//validate
	validator.validate();
	//draw
	fea::draw::Engine(&model).start();
	fea::draw::Engine::plot("Test/data/Beam 2D/Dynamic Nonlinear/Flying Beam/plot.gp");
}