//std
#include <cmath>

//Test
#include "FEA/Test/inc/Revolute3D.hpp"

//Math
#include "Math/inc/Linear/Matrix.hpp"
#include "Math/inc/Validation/Validator.hpp"

//FEA
#include "FEA/inc/Model.hpp"

#include "FEA/inc/Draw/Engine.hpp"

#include "FEA/inc/Mesh/Mesh.hpp"
#include "FEA/inc/Mesh/Nodes/DOF.hpp"
#include "FEA/inc/Mesh/Joints/Type.hpp"
#include "FEA/inc/Mesh/Joints/Revolute3D.hpp"
#include "FEA/inc/Mesh/Elements/Type.hpp"
#include "FEA/inc/Mesh/Elements/Nodal/Nodal.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"
#include "FEA/inc/Boundary/Loads/LoadCase.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/DynamicNonlinear.hpp"

/*
	Furuta pendulum: an arm that turns freely around a vertical axis, with a pendulum that swings around the axis of the arm
	at its end. The bars are rigid, with point masses at the end of the arm and of the pendulum. It starts with the
	pendulum horizontal and the whole mechanism turning around the vertical axis. The reference is the integration of the
	Lagrange equations of its two angles.
*/

//data
static const double T = 5.00e+00;
static const double g = 9.81e+00;
static const double w = 2.00e+00;
static const double R = 5.00e-01;
static const double L = 1.00e+00;
static const double M1 = 1.00e+00;
static const double M2 = 1.00e+00;

void test::revolute3D::dynamic_nonlinear::furuta_pendulum(void)
{
	//data
	fea::Model model;
	math::validation::Validator validator;
	//types
	typedef fea::mesh::nodes::DOF dof;
	typedef fea::mesh::joints::Type joint;
	typedef fea::mesh::elements::Type element;
	const dof dofs[] = {dof::Translation_1, dof::Translation_2, dof::Translation_3};
	//nodes: base, arm and pendulum
	model.mesh()->create_node(0, 0, 0);
	model.mesh()->create_node(0, 0, 0);
	model.mesh()->create_node(R, 0, 0);
	model.mesh()->create_node(R, 0, 0);
	model.mesh()->create_node(R, L, 0);
	//joints
	model.mesh()->create_joint(joint::Revolute3D, {0, 1});
	model.mesh()->create_joint(joint::Rigid3D, {1, 2});
	model.mesh()->create_joint(joint::Revolute3D, {2, 3});
	model.mesh()->create_joint(joint::Rigid3D, {3, 4});
	((fea::mesh::joints::Revolute3D*) model.mesh()->joint(0))->axis() = math::Vec3(0, 0, 1);
	((fea::mesh::joints::Revolute3D*) model.mesh()->joint(2))->axis() = math::Vec3(1, 0, 0);
	//elements
	for(uint32_t i = 0; i < 6; i++)
	{
		model.mesh()->create_element(element::Nodal, {i < 3 ? 2u : 4u});
		((fea::mesh::elements::Nodal*) model.mesh()->element(i))->dof(dofs[i % 3]);
		((fea::mesh::elements::Nodal*) model.mesh()->element(i))->inertia(i < 3 ? M1 : M2);
	}
	//supports
	model.boundary()->create_support(0, dof::Rotation_1);
	model.boundary()->create_support(0, dof::Rotation_2);
	model.boundary()->create_support(0, dof::Rotation_3);
	model.boundary()->create_support(0, dof::Translation_1);
	model.boundary()->create_support(0, dof::Translation_2);
	model.boundary()->create_support(0, dof::Translation_3);
	//initials
	model.boundary()->create_initial(1, dof::Rotation_3, 0, w);
	model.boundary()->create_initial(3, dof::Rotation_3, 0, w);
	model.boundary()->create_initial(2, dof::Translation_2, 0, +w * R);
	model.boundary()->create_initial(4, dof::Translation_1, 0, -w * L);
	model.boundary()->create_initial(4, dof::Translation_2, 0, +w * R);
	//loads
	model.boundary()->create_load_combination(0, false, 1);
	model.boundary()->create_load_case(4, dof::Translation_3, -M2 * g);
	//setup
	model.analysis()->solver_dynamic_nonlinear()->enable();
	model.analysis()->solver_dynamic_nonlinear()->silent(true);
	model.analysis()->solver_dynamic_nonlinear()->time_max(T);
	model.analysis()->solver_dynamic_nonlinear()->step_max(5000);
	model.analysis()->solver_dynamic_nonlinear()->load_combination(0);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().node(4);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().dof(dof::Translation_3);
	//solve
	model.solve();
	//save
	model.save_results("Test/data/Revolute 3D/Dynamic Nonlinear/Furuta Pendulum");
	model.analysis()->solver_dynamic_nonlinear()->save("Test/data/Revolute 3D/Dynamic Nonlinear/Furuta Pendulum/data.txt", {
		{4, dof::Translation_1}, {4, dof::Translation_2}, {4, dof::Translation_3}
	});
	//validator
	for(uint32_t i = 0; i < 3; i++)
	{
		validator.create_item();
		validator.item(i)->load_numeric("Test/data/Revolute 3D/Dynamic Nonlinear/Furuta Pendulum/data.txt", 9, 3 * i);
		validator.item(i)->load_reference("Test/data/Revolute 3D/Dynamic Nonlinear/Furuta Pendulum/reference.dat", 0, i + 1);
	}
	//validate
	validator.validate();
	//draw
	fea::draw::Engine(&model).start();
	fea::draw::Engine::plot("Test/data/Revolute 3D/Dynamic Nonlinear/Furuta Pendulum/plot.gp");
}