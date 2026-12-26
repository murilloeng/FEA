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
#include "FEA/inc/Boundary/Supports/Support.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/DynamicNonlinear.hpp"

using dof = fea::mesh::nodes::DOF;

/*
	Flexible beam attached to a hub that starts turning smoothly until it reaches a constant angular velocity (after the
	spin-up maneuver of Simo and Vu-Quoc, with other data). The beam first bends backwards, and then the centrifugal
	force straightens and stretches it. The displacements of the tip are measured in the frame turning with the hub.
	The reference is an independent model of the bending in that frame, with the stiffness given by the centrifugal
	tension, solved with polynomials. The axial displacement comes from the centrifugal stretch minus the shortening due
	to bending. In steady rotation its mean value is close to r * w^2 * L^3 / (3 * E).
*/

//data
static const double T = 2.00e+01;
static const double Ts = 1.50e+01;
static const double w = 6.00e+00;
static const uint32_t ne = 20;
static const uint32_t ns = 4000;
static const double L = 1.00e+01;
static const double d = 1.00e-01;
static const double E = 7.00e+10;
static const double r = 2.70e+03;

static double angle(double t)
{
	const double c = 2 * M_PI / Ts;
	return t < Ts ? w / Ts * (t * t / 2 + (cos(c * t) - 1) / c / c) : w * (t - Ts / 2);
}
static double velocity(double t)
{
	const double c = 2 * M_PI / Ts;
	return t < Ts ? w / Ts * (t - sin(c * t) / c) : w;
}
static double acceleration(double t)
{
	const double c = 2 * M_PI / Ts;
	return t < Ts ? w / Ts * (1 - cos(c * t)) : 0;
}

void test::beam2D::dynamic_nonlinear::spin_up(void)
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
	//motion
	model.boundary()->support(0)->state(angle);
	model.boundary()->support(0)->velocity(velocity);
	model.boundary()->support(0)->acceleration(acceleration);
	//setup
	model.analysis()->solver_dynamic_nonlinear()->enable();
	model.analysis()->solver_dynamic_nonlinear()->silent(true);
	model.analysis()->solver_dynamic_nonlinear()->time_max(T);
	model.analysis()->solver_dynamic_nonlinear()->step_max(ns);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().node(ne);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().dof(dof::Translation_2);
	model.analysis()->solver_dynamic_nonlinear()->convergence().tolerance(1.00e-03);
	model.analysis()->solver_dynamic_nonlinear()->convergence().type_set(math::solvers::Convergence::Type::Fixed);
	//solve
	model.solve();
	//save
	model.save_results("Test/data/Beam 2D/Dynamic Nonlinear/Spin Up");
	const fea::mesh::nodes::Node* node = model.mesh()->node(ne);
	FILE* file = fopen("Test/data/Beam 2D/Dynamic Nonlinear/Spin Up/data.txt", "w");
	for(uint32_t i = 0; i < model.analysis()->solver_dynamic_nonlinear()->step(); i++)
	{
		const double t = i * T / ns;
		const double q = angle(t);
		const double x1 = L + node->state(dof::Translation_1, i);
		const double x2 = 0 + node->state(dof::Translation_2, i);
		fprintf(file, "%+.6e %+.6e %+.6e\n", t, cos(q) * x1 + sin(q) * x2 - L, cos(q) * x2 - sin(q) * x1);
	}
	fclose(file);
	//validator
	for(uint32_t i = 0; i < 2; i++)
	{
		validator.create_item();
		validator.item(i)->tolerance(5.00e-03);
		validator.item(i)->load_numeric("Test/data/Beam 2D/Dynamic Nonlinear/Spin Up/data.txt", 0, i + 1);
		validator.item(i)->load_reference("Test/data/Beam 2D/Dynamic Nonlinear/Spin Up/reference.dat", 0, i + 1);
	}
	//validate
	validator.validate();
	//draw
	fea::draw::Engine(&model).start();
	fea::draw::Engine::plot("Test/data/Beam 2D/Dynamic Nonlinear/Spin Up/plot.gp");
}