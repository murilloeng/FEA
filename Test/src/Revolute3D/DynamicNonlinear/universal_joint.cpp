//std
#include <cmath>

//Test
#include "FEA/Test/inc/Revolute3D.hpp"

//Sections
#include "Sections/inc/Generic.hpp"

//Materials
#include "Materials/inc/Mechanic/Uniaxial.hpp"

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
#include "FEA/inc/Mesh/Elements/Mechanic/Beam3D.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"
#include "FEA/inc/Boundary/Loads/Node.hpp"
#include "FEA/inc/Boundary/Loads/LoadCase.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/DynamicNonlinear.hpp"

/*
	Flexible beam linked to the ground by an universal joint, which releases the rotations around the two principal axes of
	its section. Two forces act at the free end, first in y and then in z. The universal joint is made of two revolute
	joints in series, with a node without inertia between them.
	Data and published curves: Jelenic and Crisfield, "Dynamic analysis of 3D beams with joints in presence of large
	rotations", Comput. Methods Appl. Mech. Engrg. 190, 4195-4230, 2001, section 6.1. The curves were extracted from the
	vector figure 4.
*/

//data
static const uint32_t ne = 5;
static const uint32_t ns = 60;
static const double T = 1.50e+00;
static const double A = 9.00e+00;
static const double I = 6.75e+00;
static const double J = 1.35e+01;
static const double v = 3.00e-01;
static const double E = 2.10e+06;
static const double r = 7.80e-03;
static const double F = 6.00e+02;
static const double z[] = {91.65, 100.00, 40.00};

static double load(double t, double t1, double t2)
{
	const double dt = T / ns;
	return t < t1 || t > t2 ? 0 : fmin((t - t1) / dt, (t2 - t) / (t2 - t1 - dt));
}

void test::revolute3D::dynamic_nonlinear::universal_joint(void)
{
	//data
	fea::Model model;
	math::Vec3 s2, s3;
	sections::Generic section;
	materials::Uniaxial material;
	math::validation::Validator validator;
	//types
	typedef fea::mesh::nodes::DOF dof;
	typedef fea::mesh::joints::Type joint;
	typedef fea::mesh::elements::Type element;
	//nodes: ground, cross and beam
	model.mesh()->create_node(0, 0, 0);
	model.mesh()->create_node(0, 0, 0);
	for(uint32_t i = 0; i <= ne; i++)
	{
		model.mesh()->create_node(i * z[0] / ne, i * z[1] / ne, i * z[2] / ne);
	}
	//joints
	math::Vec3(z).unit().triad(s2, s3);
	model.mesh()->create_joint(joint::Revolute3D, {0, 1});
	model.mesh()->create_joint(joint::Revolute3D, {1, 2});
	((fea::mesh::joints::Revolute3D*) model.mesh()->joint(0))->axis() = s2;
	((fea::mesh::joints::Revolute3D*) model.mesh()->joint(1))->axis() = s3;
	//section
	section.area(A);
	section.inertia(0, I);
	section.inertia(1, I);
	section.shear_area(0, A);
	section.shear_area(1, A);
	section.torsion_constant(J);
	material.poisson_ratio(v);
	material.specific_mass(r);
	material.elastic_modulus(E);
	//elements
	for(uint32_t i = 0; i < ne; i++)
	{
		model.mesh()->create_element(element::Beam3D, {i + 2, i + 3});
		((fea::mesh::elements::Beam3D*) model.mesh()->element(i))->major_axis() = s3;
		((fea::mesh::elements::Beam3D*) model.mesh()->element(i))->section(&section);
		((fea::mesh::elements::Beam3D*) model.mesh()->element(i))->material(&material);
	}
	fea::mesh::elements::Beam::shear(true);
	//supports
	model.boundary()->create_support(0, dof::Rotation_1);
	model.boundary()->create_support(0, dof::Rotation_2);
	model.boundary()->create_support(0, dof::Rotation_3);
	model.boundary()->create_support(0, dof::Translation_1);
	model.boundary()->create_support(0, dof::Translation_2);
	model.boundary()->create_support(0, dof::Translation_3);
	//loads
	model.boundary()->create_load_combination(0, false, 1);
	model.boundary()->create_load_case(ne + 2, dof::Translation_2, F);
	model.boundary()->load_case(0)->create_load_node(ne + 2, dof::Translation_3, F);
	model.boundary()->load_case(0)->load_node(0)->time_function([](double t){ return load(t, 0.00, 0.60); });
	model.boundary()->load_case(0)->load_node(1)->time_function([](double t){ return load(t, 0.40, 0.90); });
	//setup
	model.analysis()->solver_dynamic_nonlinear()->enable();
	model.analysis()->solver_dynamic_nonlinear()->silent(true);
	model.analysis()->solver_dynamic_nonlinear()->time_max(T);
	model.analysis()->solver_dynamic_nonlinear()->step_max(ns);
	model.analysis()->solver_dynamic_nonlinear()->load_combination(0);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().node(ne + 2);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().dof(dof::Translation_2);
	model.analysis()->solver_dynamic_nonlinear()->convergence().tolerance(1.00e-04);
	model.analysis()->solver_dynamic_nonlinear()->convergence().type_set(math::solvers::Convergence::Type::Fixed);
	//solve
	model.solve();
	fea::mesh::elements::Beam::shear(false);
	//save
	model.save_results("Test/data/Revolute 3D/Dynamic Nonlinear/Universal Joint");
	model.analysis()->solver_dynamic_nonlinear()->save("Test/data/Revolute 3D/Dynamic Nonlinear/Universal Joint/data.txt", {
		{ne + 2, dof::Translation_2}, {ne + 2, dof::Translation_3}
	});
	//validator
	for(uint32_t i = 0; i < 2; i++)
	{
		validator.create_item();
		validator.item(i)->load_numeric("Test/data/Revolute 3D/Dynamic Nonlinear/Universal Joint/data.txt", 6, 3 * i);
		validator.item(i)->load_reference("Test/data/Revolute 3D/Dynamic Nonlinear/Universal Joint/published.dat", 0, i + 1);
	}
	//validate
	validator.validate();
	//draw
	fea::draw::Engine(&model).start();
	fea::draw::Engine::plot("Test/data/Revolute 3D/Dynamic Nonlinear/Universal Joint/plot.gp");
}