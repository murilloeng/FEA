//std
#include <cmath>

//Test
#include "FEA/Test/inc/Revolute2D.hpp"

//Math
#include "Math/inc/Validation/Validator.hpp"

//FEA
#include "FEA/inc/Model.hpp"

#include "FEA/inc/Draw/Engine.hpp"

#include "FEA/inc/Mesh/Mesh.hpp"
#include "FEA/inc/Mesh/Nodes/DOF.hpp"
#include "FEA/inc/Mesh/Joints/Type.hpp"
#include "FEA/inc/Mesh/Elements/Type.hpp"
#include "FEA/inc/Mesh/Elements/Nodal/Nodal.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/DynamicNonlinear.hpp"

/*
	Slider-crank mechanism with rigid bars, which starts from rest under a constant torque on the crank. The crank has a
	rotational inertia, and there are point masses at the crank pin and at the slider. The reference is the integration of
	the equation of motion of the mechanism, which has a single degree of freedom.
*/

//data
static const double T = 5.00e+00;
static const double Q = 1.00e+00;
static const double R = 5.00e-01;
static const double L = 1.20e+00;
static const double J = 1.00e-01;
static const double M1 = 5.00e-01;
static const double M2 = 1.00e+00;

void test::revolute2D::dynamic_nonlinear::slider_crank(void)
{
	//data
	fea::Model model;
	math::validation::Validator validator;
	//types
	typedef fea::mesh::nodes::DOF dof;
	typedef fea::mesh::joints::Type joint;
	typedef fea::mesh::elements::Type element;
	//nodes
	model.mesh()->create_node(0, 0, 0);
	model.mesh()->create_node(R, 0, 0);
	model.mesh()->create_node(R, 0, 0);
	model.mesh()->create_node(R + L, 0, 0);
	//joints
	model.mesh()->create_joint(joint::Rigid2D, {0, 1});
	model.mesh()->create_joint(joint::Revolute2D, {1, 2});
	model.mesh()->create_joint(joint::Rigid2D, {2, 3});
	//elements
	model.mesh()->create_element(element::Nodal, {0});
	model.mesh()->create_element(element::Nodal, {1});
	model.mesh()->create_element(element::Nodal, {1});
	model.mesh()->create_element(element::Nodal, {3});
	((fea::mesh::elements::Nodal*) model.mesh()->element(0))->inertia(J);
	((fea::mesh::elements::Nodal*) model.mesh()->element(1))->inertia(M1);
	((fea::mesh::elements::Nodal*) model.mesh()->element(2))->inertia(M1);
	((fea::mesh::elements::Nodal*) model.mesh()->element(3))->inertia(M2);
	((fea::mesh::elements::Nodal*) model.mesh()->element(0))->dof(dof::Rotation_3);
	((fea::mesh::elements::Nodal*) model.mesh()->element(1))->dof(dof::Translation_1);
	((fea::mesh::elements::Nodal*) model.mesh()->element(2))->dof(dof::Translation_2);
	((fea::mesh::elements::Nodal*) model.mesh()->element(3))->dof(dof::Translation_1);
	//supports
	model.boundary()->create_support(0, dof::Translation_1);
	model.boundary()->create_support(0, dof::Translation_2);
	model.boundary()->create_support(3, dof::Translation_2);
	//loads
	model.boundary()->create_load_case(0, dof::Rotation_3, Q);
	model.boundary()->create_load_combination(0, false, 1);
	//setup
	model.analysis()->solver_dynamic_nonlinear()->enable();
	model.analysis()->solver_dynamic_nonlinear()->silent(true);
	model.analysis()->solver_dynamic_nonlinear()->time_max(T);
	model.analysis()->solver_dynamic_nonlinear()->step_max(2000);
	model.analysis()->solver_dynamic_nonlinear()->load_combination(0);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().node(3);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().dof(dof::Translation_1);
	//solve
	model.solve();
	//save
	model.save_results("Test/data/Revolute 2D/Dynamic Nonlinear/Slider Crank");
	model.analysis()->solver_dynamic_nonlinear()->save("Test/data/Revolute 2D/Dynamic Nonlinear/Slider Crank/data.txt", {
		{0, dof::Rotation_3}, {2, dof::Rotation_3}, {3, dof::Translation_1}
	});
	//validator
	for(uint32_t i = 0; i < 3; i++)
	{
		validator.create_item();
		validator.item(i)->load_numeric("Test/data/Revolute 2D/Dynamic Nonlinear/Slider Crank/data.txt", 9, 3 * i);
		validator.item(i)->load_reference("Test/data/Revolute 2D/Dynamic Nonlinear/Slider Crank/reference.dat", 0, i + 1);
	}
	//validate
	validator.validate();
	//draw
	fea::draw::Engine(&model).start();
	fea::draw::Engine::plot("Test/data/Revolute 2D/Dynamic Nonlinear/Slider Crank/plot.gp");
}