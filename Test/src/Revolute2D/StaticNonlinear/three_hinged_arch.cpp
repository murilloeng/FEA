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
#include "FEA/inc/Analysis/Solvers/StaticNonlinear.hpp"

/*
	Shallow arch made of two rigid bars linked by a hinge at the apex, with one support held by a horizontal spring. Under a
	vertical force at the apex the arch flattens, snaps through and hangs from its supports. The equilibrium path is exact:
	the force is the derivative of the energy of the spring with respect to the height of the apex.
*/

//data
static const double H = 3.00e-01;
static const double R = 1.00e+00;
static const double K = 1.00e+03;
static const double L = sqrt(H * H + R * R);

static double function(double u)
{
	const double c = sqrt(L * L - (H + u) * (H + u));
	return 4 * (c - R) * (H + u) / c / R;
}

void test::revolute2D::static_nonlinear::three_hinged_arch(void)
{
	//data
	fea::Model model;
	math::validation::Validator validator;
	//types
	typedef fea::mesh::nodes::DOF dof;
	typedef fea::mesh::joints::Type joint;
	typedef fea::mesh::elements::Type element;
	//nodes
	model.mesh()->create_node(-R, 0, 0);
	model.mesh()->create_node(+0, H, 0);
	model.mesh()->create_node(+0, H, 0);
	model.mesh()->create_node(+R, 0, 0);
	//joints
	model.mesh()->create_joint(joint::Rigid2D, {0, 1});
	model.mesh()->create_joint(joint::Revolute2D, {1, 2});
	model.mesh()->create_joint(joint::Rigid2D, {2, 3});
	//elements
	model.mesh()->create_element(element::Nodal, {3});
	((fea::mesh::elements::Nodal*) model.mesh()->element(0))->stiffness(K);
	((fea::mesh::elements::Nodal*) model.mesh()->element(0))->dof(dof::Translation_1);
	//supports
	model.boundary()->create_support(0, dof::Translation_1);
	model.boundary()->create_support(0, dof::Translation_2);
	model.boundary()->create_support(3, dof::Translation_2);
	//loads
	model.boundary()->create_load_combination(0, false, 1);
	model.boundary()->create_load_case(1, dof::Translation_2, -K * R);
	//setup
	model.analysis()->solver_static_nonlinear()->enable();
	model.analysis()->solver_static_nonlinear()->silent(true);
	model.analysis()->solver_static_nonlinear()->step_max(400);
	model.analysis()->solver_static_nonlinear()->step_size(1.00e-03);
	model.analysis()->solver_static_nonlinear()->load_combination(0);
	model.analysis()->solver_static_nonlinear()->watch_dof().node(1);
	model.analysis()->solver_static_nonlinear()->watch_dof().dof(dof::Translation_2);
	model.analysis()->solver_static_nonlinear()->convergence().type_add(math::solvers::Convergence::Type::State);
	model.analysis()->solver_static_nonlinear()->stop_criteria().state_min(-7.00e-01);
	model.analysis()->solver_static_nonlinear()->stop_criteria().add_type(math::solvers::StopCriteria::Type::StateLimitMinimum);
	model.analysis()->solver_static_nonlinear()->continuation().type(math::solvers::Continuation::Type::ArcLengthCylindrical);
	//solve
	model.solve();
	//save
	model.save_results("Test/data/Revolute 2D/Static Nonlinear/Three Hinged Arch");
	model.analysis()->solver_static_nonlinear()->save("Test/data/Revolute 2D/Static Nonlinear/Three Hinged Arch/data.txt", {{1, dof::Translation_2}});
	//validator
	validator.create_item();
	validator.item(0)->function(function);
	validator.item(0)->load_numeric("Test/data/Revolute 2D/Static Nonlinear/Three Hinged Arch/data.txt", 0, 1);
	//validate
	validator.validate();
	//draw
	fea::draw::Engine(&model).start();
	fea::draw::Engine::plot("Test/data/Revolute 2D/Static Nonlinear/Three Hinged Arch/plot.gp");
}