// Loads a scene through the installed OpenMVS libraries, see CMakeLists.txt
#include <MVS.h>
#include <iostream>

int main(int argc, char** argv)
{
	MVS::Scene scene;
	if (argc > 1 && !scene.Load(argv[1]))
		return EXIT_FAILURE;
	std::cout << scene.images.size() << " images, " << scene.pointcloud.points.size() << " points" << std::endl;
	return EXIT_SUCCESS;
}
