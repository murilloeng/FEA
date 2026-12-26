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
#include "FEA/inc/Mesh/Elements/Nodal/Nodal.hpp"
#include "FEA/inc/Mesh/Elements/Mechanic/Truss2D.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/DynamicNonlinear.hpp"

using dof = fea::mesh::nodes::DOF;
using strain = fea::mesh::elements::StrainMeasure;

/*
	Mass M hanging from a soft bar without mass, which is a spring of stiffness K = EA / L with the Linear measure.
	With K = 3 * M * g / L the bar is stretched by L / 3 at rest, and its bouncing frequency sqrt(K / M) is twice the
	swinging one sqrt(g / (4 * L / 3)). In this resonance the vertical motion is unstable: the energy goes from bouncing
	to swinging and back again. The mass is released from rest below the equilibrium position and slightly to the side.
	The reference is the integration of M * x'' = -K * (|x| - L) * x / |x| + M * g.
*/

//data
static const double T = 2.00e+01;
static const double L = 1.00e+00;
static const double M = 1.00e+00;
static const double g = 9.81e+00;
static const double d = 1.00e-02;
static const double K = 3 * M * g / L;
static const double us = 5.00e-02;
static const double vs = -L / 3 - 3.00e-01;

void test::truss2D::dynamic_nonlinear::elastic_pendulum(void)
{
	//data
	fea::Model model;
	sections::Circle section;
	materials::Uniaxial material;
	math::validation::Validator validator;
	//nodes
	model.mesh()->create_node(0, 0, 0);
	model.mesh()->create_node(0, -L, 0);
	//section
	section.diameter(d);
	section.compute();
	material.elastic_modulus(K * L / section.area());
	//elements
	model.mesh()->create_element(fea::mesh::elements::Type::Truss2D, {0, 1});
	((fea::mesh::elements::Truss2D*) model.mesh()->element(0))->section(&section);
	((fea::mesh::elements::Truss2D*) model.mesh()->element(0))->material(&material);
	fea::mesh::elements::Truss::strain_measure(strain::Linear);
	//mass
	model.mesh()->create_element(fea::mesh::elements::Type::Nodal, {1});
	model.mesh()->create_element(fea::mesh::elements::Type::Nodal, {1});
	((fea::mesh::elements::Nodal*) model.mesh()->element(1))->inertia(M);
	((fea::mesh::elements::Nodal*) model.mesh()->element(2))->inertia(M);
	((fea::mesh::elements::Nodal*) model.mesh()->element(1))->dof(dof::Translation_1);
	((fea::mesh::elements::Nodal*) model.mesh()->element(2))->dof(dof::Translation_2);
	//supports
	model.boundary()->create_support(0, dof::Translation_1);
	model.boundary()->create_support(0, dof::Translation_2);
	//initials
	model.boundary()->create_initial(1, dof::Translation_1, us, 0);
	model.boundary()->create_initial(1, dof::Translation_2, vs, 0);
	//loads
	model.boundary()->create_load_combination(0, false, 1);
	model.boundary()->create_load_case(1, dof::Translation_2, -M * g);
	//setup
	model.analysis()->solver_dynamic_nonlinear()->enable();
	model.analysis()->solver_dynamic_nonlinear()->silent(true);
	model.analysis()->solver_dynamic_nonlinear()->time_max(T);
	model.analysis()->solver_dynamic_nonlinear()->step_max(10000);
	model.analysis()->solver_dynamic_nonlinear()->load_combination(0);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().node(1);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().dof(dof::Translation_1);
	//solve
	model.solve();
	//save
	model.save_results("Test/data/Truss 2D/Dynamic Nonlinear/Elastic Pendulum");
	model.analysis()->solver_dynamic_nonlinear()->save("Test/data/Truss 2D/Dynamic Nonlinear/Elastic Pendulum/data.txt", {
		{1, dof::Translation_1}, {1, dof::Translation_2}
	});
	//validator
	for(uint32_t i = 0; i < 2; i++)
	{
		validator.create_item();
		validator.item(i)->tolerance(1.00e-03);
		validator.item(i)->load_numeric("Test/data/Truss 2D/Dynamic Nonlinear/Elastic Pendulum/data.txt", 6, 3 * i);
		validator.item(i)->load_reference("Test/data/Truss 2D/Dynamic Nonlinear/Elastic Pendulum/reference.dat", 0, i + 1);
	}
	//validate
	validator.validate();
	//draw
	fea::draw::Engine(&model).start();
	fea::draw::Engine::plot("Test/data/Truss 2D/Dynamic Nonlinear/Elastic Pendulum/plot.gp");
}