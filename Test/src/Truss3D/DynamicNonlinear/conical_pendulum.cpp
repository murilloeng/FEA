//std
#include <cmath>
#include <string>
#include <vector>

//Test
#include "FEA/Test/inc/Truss3D.hpp"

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
#include "FEA/inc/Mesh/Elements/Force.hpp"
#include "FEA/inc/Mesh/Elements/Mechanic/Truss3D.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/DynamicNonlinear.hpp"

using dof = fea::mesh::nodes::DOF;
using strain = fea::mesh::elements::StrainMeasure;

/*
	Uniform bar hinged at one end, with gravity along -3, turning around the vertical at a constant angle q from it.
	The moments balance if w^2 = 3 * g / (2 * L * cos(q)). The axial force varies along the bar, and its mean value,
	which is the one given by the element, is m * g / (2 * cos(q)).
	Both the motion and the axial force are validated, the second one as a function of the angle. The initial state
	gives the bar the stretch of its axial force, which avoids axial vibrations.
*/

//data
static const double np = 2;
static const double L = 1.00e+00;
static const double g = 9.81e+00;
static const double d = 1.00e-02;
static const double E = 2.10e+11;
static const double r = 7.85e+03;

static double run(double angle, bool draw)
{
	//data
	fea::Model model;
	sections::Circle section;
	materials::Uniaxial material;
	math::validation::Validator validator;
	const double q = M_PI * angle / 180;
	const double w = sqrt(3 * g / L / cos(q) / 2);
	const std::string name = std::to_string(int32_t(angle));
	const std::string path = "Test/data/Truss 3D/Dynamic Nonlinear/Conical Pendulum/" + name + ".txt";
	//nodes
	model.mesh()->create_node(0, 0, 0);
	model.mesh()->create_node(L * sin(q), 0, -L * cos(q));
	//section
	section.diameter(d);
	section.compute();
	material.elastic_modulus(E);
	material.specific_mass(r);
	//elements
	model.mesh()->create_element(fea::mesh::elements::Type::Truss3D, {0, 1});
	((fea::mesh::elements::Truss3D*) model.mesh()->element(0))->section(&section);
	((fea::mesh::elements::Truss3D*) model.mesh()->element(0))->material(&material);
	fea::mesh::elements::Truss::strain_measure(strain::Linear);
	//supports
	model.boundary()->create_support(0, dof::Translation_1);
	model.boundary()->create_support(0, dof::Translation_2);
	model.boundary()->create_support(0, dof::Translation_3);
	//initials
	const double m = r * section.area() * L;
	const double u = m * g / cos(q) / 2 * L / E / section.area();
	model.boundary()->create_initial(1, dof::Translation_1, +u * sin(q), 0);
	model.boundary()->create_initial(1, dof::Translation_3, -u * cos(q), 0);
	model.boundary()->create_initial(1, dof::Translation_2, 0, w * L * sin(q));
	//loads
	model.boundary()->create_load_combination(0, false, 1);
	model.boundary()->create_load_case(1, dof::Translation_3, -m * g / 2);
	//setup
	model.analysis()->solver_dynamic_nonlinear()->enable();
	model.analysis()->solver_dynamic_nonlinear()->silent(true);
	model.analysis()->solver_dynamic_nonlinear()->time_max(np * 2 * M_PI / w);
	model.analysis()->solver_dynamic_nonlinear()->step_max(2000);
	model.analysis()->solver_dynamic_nonlinear()->load_combination(0);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().node(1);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().dof(dof::Translation_1);
	//solve
	model.solve();
	//save
	model.save_results("Test/data/Truss 3D/Dynamic Nonlinear/Conical Pendulum");
	model.analysis()->solver_dynamic_nonlinear()->save(path.c_str(), {
		{1, dof::Translation_1}, {1, dof::Translation_2}
	});
	//validator
	const double R = L * sin(q);
	validator.create_item();
	validator.create_item();
	validator.item(0)->tolerance(1.00e-03);
	validator.item(1)->tolerance(1.00e-03);
	validator.item(0)->load_numeric(path.c_str(), 6, 0);
	validator.item(1)->load_numeric(path.c_str(), 6, 3);
	validator.item(1)->function([R, w](double t){ return R * sin(w * t); });
	validator.item(0)->function([R, w](double t){ return R * (cos(w * t) - 1); });
	//validate
	printf("Motion %s: ", name.c_str());
	validator.validate();
	//draw
	if(draw) fea::draw::Engine(&model).start();
	//axial force
	double force = 0;
	std::vector<float> forces(model.analysis()->solver_dynamic_nonlinear()->draw_steps());
	model.analysis()->solver_dynamic_nonlinear()->draw_forces(forces.data(), fea::mesh::elements::Force::Axial);
	for(float f : forces) force += f / forces.size();
	return force / (m * g);
}

void test::truss3D::dynamic_nonlinear::conical_pendulum(void)
{
	//data
	std::vector<double> angles, forces;
	math::validation::Validator validator;
	//angles
	for(uint32_t i = 1; i <= 5; i++)
	{
		angles.push_back(15 * i);
		forces.push_back(run(15 * i, i == 3));
	}
	//save
	FILE* file = fopen("Test/data/Truss 3D/Dynamic Nonlinear/Conical Pendulum/forces.txt", "w");
	for(uint32_t i = 0; i < 5; i++) fprintf(file, "%+.6e %+.6e\n", angles[i], forces[i]);
	fclose(file);
	//validator
	validator.create_item();
	validator.item(0)->tolerance(1.00e-03);
	validator.item(0)->load_numeric(angles.data(), forces.data(), 5);
	validator.item(0)->function([](double angle){ return 1 / cos(M_PI * angle / 180) / 2; });
	//validate
	printf("Axial force: ");
	validator.validate();
	fea::draw::Engine::plot("Test/data/Truss 3D/Dynamic Nonlinear/Conical Pendulum/plot.gp");
}