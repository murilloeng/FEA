//std
#include <cmath>

//Test
#include "FEA/Test/inc/Truss2D.hpp"

//Sections
#include "Sections/inc/Circle.hpp"

//Materials
#include "Materials/inc/Mechanic/Uniaxial.hpp"

//Math
#include "Math/inc/Validation/Validator.hpp"

//FEA
#include "FEA/inc/Model.hpp"

#include "FEA/inc/Draw/Engine.hpp"

#include "FEA/inc/Mesh/Mesh.hpp"
#include "FEA/inc/Mesh/Nodes/DOF.hpp"
#include "FEA/inc/Mesh/Elements/Type.hpp"
#include "FEA/inc/Mesh/Elements/Mechanic/Truss2D.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"
#include "FEA/inc/Boundary/Loads/LoadCase.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/DynamicNonlinear.hpp"

using dof = fea::mesh::nodes::DOF;
using strain = fea::mesh::elements::StrainMeasure;

/*
	Two uniform bars hinged to each other and to a support, released from rest. The mass comes from the bars, and the
	two trusses share the middle node, which is already a hinge. The consistent nodal loads of the weights are
	(m1 + m2) * g / 2 at the middle node and m2 * g / 2 at the free node.
	The reference is the integration of the lagrange equations of the rigid bars.
*/

//data
static const double T = 5.00e+00;
static const double L1 = 1.00e+00;
static const double L2 = 1.00e+00;
static const double q1 = +M_PI / 4;
static const double q2 = -M_PI / 4;
static const double g = 9.81e+00;
static const double d = 1.00e-02;
static const double E = 2.10e+11;
static const double r = 7.85e+03;

void test::truss2D::dynamic_nonlinear::double_pendulum(void)
{
	//data
	fea::Model model;
	sections::Circle section;
	materials::Uniaxial material;
	math::validation::Validator validator;
	//nodes
	const double x1 = L1 * sin(q1), y1 = -L1 * cos(q1);
	const double x2 = x1 + L2 * sin(q2), y2 = y1 - L2 * cos(q2);
	model.mesh()->create_node(0, 0, 0);
	model.mesh()->create_node(x1, y1, 0);
	model.mesh()->create_node(x2, y2, 0);
	//section
	section.diameter(d);
	section.compute();
	material.elastic_modulus(E);
	material.specific_mass(r);
	//elements
	for(uint32_t i = 0; i < 2; i++)
	{
		model.mesh()->create_element(fea::mesh::elements::Type::Truss2D, {i, i + 1});
		((fea::mesh::elements::Truss2D*) model.mesh()->element(i))->section(&section);
		((fea::mesh::elements::Truss2D*) model.mesh()->element(i))->material(&material);
	}
	fea::mesh::elements::Truss::strain_measure(strain::Linear);
	//supports
	model.boundary()->create_support(0, dof::Translation_1);
	model.boundary()->create_support(0, dof::Translation_2);
	//loads
	const double m1 = r * section.area() * L1;
	const double m2 = r * section.area() * L2;
	model.boundary()->create_load_case();
	model.boundary()->load_case(0)->create_load_node(1, dof::Translation_2, -(m1 + m2) * g / 2);
	model.boundary()->load_case(0)->create_load_node(2, dof::Translation_2, -m2 * g / 2);
	model.boundary()->create_load_combination(0, false, 1);
	//setup
	model.analysis()->solver_dynamic_nonlinear()->enable();
	model.analysis()->solver_dynamic_nonlinear()->silent(true);
	model.analysis()->solver_dynamic_nonlinear()->time_max(T);
	model.analysis()->solver_dynamic_nonlinear()->step_max(2000);
	model.analysis()->solver_dynamic_nonlinear()->load_combination(0);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().node(2);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().dof(dof::Translation_2);
	//solve
	model.solve();
	//save
	model.save_results("Test/data/Truss 2D/Dynamic Nonlinear/Double Pendulum");
	model.analysis()->solver_dynamic_nonlinear()->save("Test/data/Truss 2D/Dynamic Nonlinear/Double Pendulum/data.txt", {
		{1, dof::Translation_1}, {1, dof::Translation_2}, {2, dof::Translation_1}, {2, dof::Translation_2}
	});
	//validator
	for(uint32_t i = 0; i < 4; i++)
	{
		validator.create_item();
		validator.item(i)->tolerance(1.00e-03);
		validator.item(i)->load_numeric("Test/data/Truss 2D/Dynamic Nonlinear/Double Pendulum/data.txt", 12, 3 * i);
		validator.item(i)->load_reference("Test/data/Truss 2D/Dynamic Nonlinear/Double Pendulum/reference.dat", 0, i + 1);
	}
	//validate
	validator.validate();
	//draw
	fea::draw::Engine(&model).start();
	fea::draw::Engine::plot("Test/data/Truss 2D/Dynamic Nonlinear/Double Pendulum/plot.gp");
}