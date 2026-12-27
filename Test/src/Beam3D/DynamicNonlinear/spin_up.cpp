//std
#include <cmath>

//Test
#include "FEA/Test/inc/Beam3D.hpp"

//Sections
#include "Sections/inc/Generic.hpp"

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
#include "FEA/inc/Mesh/Elements/Mechanic/Beam3D.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"
#include "FEA/inc/Boundary/Supports/Support.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/DynamicNonlinear.hpp"

using dof = fea::mesh::nodes::DOF;

/*
	Spin-up maneuver: flexible beam attached to a hub that starts turning around axis 3 until it reaches 6 rad/s at
	t = 15. The beam bends backwards, and then the centrifugal force straightens and stretches it.
	Data and published curves: Simo and Vu-Quoc, "On the dynamics of finite-strain rods undergoing large motions - the
	three-dimensional case", report UCB/ERL M86/11, 1986.
	The published displacements of the tip, relative to the turning axes, were digitized from the scanned figure 5.1.2.
	The paper also gives the steady extension 5.14e-4, which is A * r * w^2 * L^3 / (3 * EA).
*/

//data
static const double w = 6.00e+00;
static const uint32_t ne = 10;
static const uint32_t ns = 6000;
static const double T = 3.00e+01;
static const double Ts = 1.50e+01;
static const double L = 1.00e+01;
static const double Ar = 1.20e+00;
static const double EA = 2.80e+07;
static const double GA = 1.00e+07;
static const double EI = 1.40e+04;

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

void test::beam3D::dynamic_nonlinear::spin_up(void)
{
	//data
	fea::Model model;
	sections::Generic section;
	materials::Uniaxial material;
	math::validation::Validator validator;
	//section
	section.area(1);
	section.inertia(0, EI / EA);
	section.inertia(1, EI / EA);
	section.shear_area(0, 2 * GA / EA);
	section.shear_area(1, 2 * GA / EA);
	section.torsion_constant(2 * EI / EA);
	material.specific_mass(Ar);
	material.elastic_modulus(EA);
	//nodes
	for(uint32_t i = 0; i <= ne; i++)
	{
		model.mesh()->create_node(i * L / ne, 0, 0);
	}
	//elements
	for(uint32_t i = 0; i < ne; i++)
	{
		model.mesh()->create_element(fea::mesh::elements::Type::Beam3D, {i, i + 1});
		((fea::mesh::elements::Beam3D*) model.mesh()->element(i))->section(&section);
		((fea::mesh::elements::Beam3D*) model.mesh()->element(i))->material(&material);
	}
	fea::mesh::elements::Beam::shear(true);
	//supports
	model.boundary()->create_support(0, dof::Translation_1);
	model.boundary()->create_support(0, dof::Translation_2);
	model.boundary()->create_support(0, dof::Translation_3);
	model.boundary()->create_support(0, dof::Rotation_1);
	model.boundary()->create_support(0, dof::Rotation_2);
	model.boundary()->create_support(0, dof::Rotation_3);
	//motion
	model.boundary()->support(5)->state(angle);
	model.boundary()->support(5)->velocity(velocity);
	model.boundary()->support(5)->acceleration(acceleration);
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
	fea::mesh::elements::Beam::shear(false);
	//save
	model.save_results("Test/data/Beam 3D/Dynamic Nonlinear/Spin Up");
	const fea::mesh::nodes::Node* node = model.mesh()->node(ne);
	FILE* file = fopen("Test/data/Beam 3D/Dynamic Nonlinear/Spin Up/data.txt", "w");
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
		validator.item(i)->load_numeric("Test/data/Beam 3D/Dynamic Nonlinear/Spin Up/data.txt", 0, i + 1);
		validator.item(i)->load_reference(i == 0 ? "Test/data/Beam 3D/Dynamic Nonlinear/Spin Up/published-u.dat" : "Test/data/Beam 3D/Dynamic Nonlinear/Spin Up/published-v.dat", 0, 1);
	}
	//validate
	validator.validate();
	//draw
	fea::draw::Engine(&model).start();
	fea::draw::Engine::plot("Test/data/Beam 3D/Dynamic Nonlinear/Spin Up/plot.gp");
}