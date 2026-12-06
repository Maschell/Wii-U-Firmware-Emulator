
#pragma once

#include "common/refcountedobj.h"
#include "common/stringutils.h"

class OutputTextStream : public RefCountedObj {
public:
	template <class... Args>
	void write(std::string str, Args... args) {
		std::string s = StringUtils::format(str, args...);
		write(s);
	}
	
	virtual void write(std::string str) = 0;
	
	// Waits until the text written so far has left the stream (Sys::err
	// writes from its own thread)
	virtual void flush() {}
};
